"""Automated flight tests for the Safir via the X-Plane 12 web API.

A 10 Hz WebSocket stream feeds simple PID loops that fly the aircraft (yoke override),
so we can measure climb rate, level speeds, stall speeds etc. and compare with the AFM.

Usage: .venv/bin/python tools/flighttest.py <test> [...]
  tests: trim | climb | vmax | cruise | stall | glide | takeoff | all
"""
from __future__ import annotations

import json
import math
import sys
import threading
import time
from pathlib import Path

import websocket

from xpapi import SAFIR, XP, isa_weather, safir_weight

LOGDIR = Path(__file__).resolve().parent.parent / "tests" / "logs"
LAT, LON = 59.95, 24.95          # Gulf of Finland, south of Helsinki: flat, sea level
KT = 0.514444
FT = 0.3048

STATE = {
    "ias": "sim/flightmodel/position/indicated_airspeed",
    "tas": "sim/flightmodel/position/true_airspeed",
    "theta": "sim/flightmodel/position/theta",
    "phi": "sim/flightmodel/position/phi",
    "psi": "sim/flightmodel/position/psi",
    "P": "sim/flightmodel/position/P",
    "Q": "sim/flightmodel/position/Q",
    "R": "sim/flightmodel/position/R",
    "alpha": "sim/flightmodel/position/alpha",
    "beta": "sim/flightmodel/position/beta",
    "vs": "sim/flightmodel/position/vh_ind_fpm",
    "alt": "sim/flightmodel/position/elevation",
    "agl": "sim/flightmodel/position/y_agl",
    "gs": "sim/flightmodel/position/groundspeed",
    "x": "sim/flightmodel/position/local_x",
    "z": "sim/flightmodel/position/local_z",
    "rpm": "sim/cockpit2/engine/indicators/engine_speed_rpm",
    "mp": "sim/cockpit2/engine/indicators/MPR_in_hg",
    "pwr": "sim/flightmodel/engine/ENGN_power",
    "onground": "sim/flightmodel/failures/onground_any",
    "stallwarn": "sim/flightmodel/failures/stallwarning",
    "mass": "sim/flightmodel/weight/m_total",
    "flap": "sim/flightmodel2/wing/flap1_deg",
    "gear": "sim/flightmodel2/gear/deploy_ratio",
    "elev_deg": "sim/flightmodel2/wing/elevator1_deg",
    "cd": "sim/flightmodel/misc/cd_overall",
    "cl": "sim/flightmodel/misc/cl_overall",
    "g": "sim/flightmodel/forces/g_nrml",
}
ARRAY0 = {"rpm", "mp", "pwr", "flap", "gear", "elev_deg"}

CTRL = {
    "override": "sim/operation/override/override_joystick",
    "pitch": "sim/joystick/yoke_pitch_ratio",
    "roll": "sim/joystick/yoke_roll_ratio",
    "yaw": "sim/joystick/yoke_heading_ratio",
    "throttle": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "prop_rad": "sim/cockpit2/engine/actuators/prop_rotation_speed_rad_sec_all",
    "mixture": "sim/cockpit2/engine/actuators/mixture_ratio_all",
    "gear_down": "sim/cockpit2/controls/gear_handle_down",
    "flap_handle": "sim/cockpit2/controls/flap_ratio",
    "trim": "sim/cockpit2/controls/elevator_trim",
    "brakes": "sim/cockpit2/controls/parking_brake_ratio",
}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def rpm_rad(rpm):
    return rpm * 2 * math.pi / 60


_OPEN: list = []


class Live:
    """WebSocket subscription to STATE datarefs plus fast writes."""

    def __init__(self, xp: XP):
        while _OPEN:                      # never leave an old socket subscribed
            _OPEN.pop().close()
        _OPEN.append(self)
        self.xp = xp
        self.ws = websocket.create_connection("ws://localhost:8086/api/v3", timeout=10)
        self._req = int(time.time()) % 1_000_000
        self._lock = threading.Lock()
        self.vals: dict[str, object] = {}
        self._new = threading.Event()
        self._id2key = {}
        subs = []
        for key, name in STATE.items():
            i = xp.dref_id(name)
            self._id2key[i] = key
            subs.append({"id": i, "index": 0} if key in ARRAY0 else {"id": i})
        self.cid = {k: xp.dref_id(n) for k, n in CTRL.items()}
        self._send("dataref_subscribe_values", {"datarefs": subs})
        self._alive = True
        threading.Thread(target=self._reader, daemon=True).start()
        self.wait(60)

    def _send(self, typ, params):
        with self._lock:
            self._req += 1
            self.ws.send(json.dumps({"req_id": self._req, "type": typ, "params": params}))

    def _reader(self):
        while self._alive:
            try:
                msg = json.loads(self.ws.recv())
            except Exception:
                break
            if msg.get("type") == "dataref_update_values":
                for k, v in msg["data"].items():
                    key = self._id2key.get(int(k))
                    if key:
                        self.vals[key] = v[0] if isinstance(v, list) and key in ARRAY0 else v
                self._new.set()
            elif msg.get("type") == "result" and not msg.get("success"):
                print("WS error:", msg, file=sys.stderr)

    def wait(self, timeout=10.0):
        self._new.clear()
        if not self._new.wait(timeout):
            raise TimeoutError("no dataref update from X-Plane")
        return self.vals

    def set(self, **kw):
        self._send("dataref_set_values",
                   {"datarefs": [{"id": self.cid[k], "value": float(v)} for k, v in kw.items()]})

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        if not self._alive:
            return
        self._alive = False
        try:
            self._send("dataref_unsubscribe_values", {"datarefs": "all"})
            self.set(override=0)
            self.ws.close()
        except Exception:
            pass


class Upset(RuntimeError):
    pass


class PID:
    def __init__(self, kp, ki, kd, lo=-1.0, hi=1.0, i_lim=None):
        self.kp, self.ki, self.kd, self.lo, self.hi = kp, ki, kd, lo, hi
        self.i = 0.0
        self.i_lim = i_lim if i_lim is not None else hi

    def __call__(self, err, rate=0.0, dt=0.1):
        self.i = clamp(self.i + self.ki * err * dt, -self.i_lim, self.i_lim)
        return clamp(self.kp * err + self.i - self.kd * rate, self.lo, self.hi)


class Pilot:
    """Attitude/speed/altitude hold autopilot driving the yoke override."""

    def __init__(self, live: Live, hdg: float):
        self.L = live
        self.hdg = hdg
        self.pitch_pid = PID(0.07, 0.04, 0.025, i_lim=0.8)
        self.roll_pid = PID(0.03, 0.004, 0.005, i_lim=0.2)
        self.allow_upset = False
        self.speed_pid = PID(0.6, 0.06, 0.0, lo=-15, hi=25, i_lim=12)   # -> theta cmd (deg)
        self.vs_pid = PID(0.004, 0.0015, 0.0, lo=-12, hi=20, i_lim=10)   # fpm -> theta cmd
        self.theta_base = 3.0
        self.yaw = 0.0
        self.yaw_trim = 0.0
        self.settle = 30            # first 3 s after an air start: hold a gentle attitude
        self.log = []
        live.set(override=1)

    def step(self, mode: str, target: float, *, bank: float | None = None, dt: float = 0.1) -> dict:
        s = self.L.wait()
        if self.settle > 0 and not s["onground"]:
            self.settle -= 1
            mode, target = "theta", 2.0
        if mode == "speed":                       # hold IAS with pitch (pitch up if fast)
            theta_cmd = self.theta_base + self.speed_pid(s["ias"] - target, dt=dt)
        elif mode == "alt":                       # hold altitude via commanded VS
            vs_cmd = clamp((target - s["alt"]) / FT * 3.0, -700, 700)
            theta_cmd = self.theta_base + self.vs_pid(vs_cmd - s["vs"], dt=dt)
        elif mode == "theta":
            theta_cmd = target
        else:
            raise ValueError(mode)
        if not self.allow_upset and (abs(s["phi"]) > 40 or not -30 < s["theta"] < 35):
            self.L.set(pitch=0.0, roll=0.0, yaw=0.0, throttle=0.0)
            save("upset_last", {"log": self.log + [dict(s, t=time.time())]})
            raise Upset(f"attitude out of bounds: phi {s['phi']:.1f} theta {s['theta']:.1f}")
        # control power grows with dynamic pressure: scale loop gains by (90 kt / IAS)^2
        k = clamp((90.0 / max(s["ias"], 40.0)) ** 2, 0.25, 2.5)
        elev = clamp(k * self.pitch_pid(theta_cmd - s["theta"], s["Q"], dt), -1, 1)
        if bank is None:
            herr = (self.hdg - s["psi"] + 540) % 360 - 180
            bank = clamp(herr * 1.5, -20, 20)
        ail = clamp(k * self.roll_pid(bank - s["phi"], s["P"], dt), -1, 1)
        if s["onground"]:
            # on the runway: steer (rudder + nose wheel) to hold heading
            herr = (self.hdg - s["psi"] + 540) % 360 - 180
            self.yaw = clamp(0.08 * herr - 0.03 * s["R"], -1, 1)
        else:
            # airborne: centre the ball. Slow integrator for the trim + damped proportional part
            # (sign verified in the trim test: positive beta needs negative yoke_heading_ratio)
            self.yaw_trim = clamp(self.yaw_trim - 0.0015 * s["beta"], -0.4, 0.4)
            self.yaw = clamp(self.yaw_trim + k * (-0.02 * s["beta"] - 0.015 * s["R"]), -0.8, 0.8)
        self.L.set(pitch=elev, roll=ail, yaw=self.yaw)
        rec = dict(s, t=time.time(), elev=elev, ail=ail, rud=self.yaw, theta_cmd=theta_cmd)
        self.log.append(rec)
        return rec


def start_air(xp: XP, alt_m: float, kias: float, hdg: float = 180.0, weight=None, temp_c=15.0):
    tas = kias * KT * math.sqrt(1.225 / isa_density(alt_m))
    xp.new_flight({
        "aircraft": {"path": SAFIR},
        "lle_air_start": {"latitude": LAT, "longitude": LON, "elevation_in_meters": alt_m,
                          "heading_true": hdg, "speed_in_meters_per_second": tas},
        "weight": weight or safir_weight(),
        "engine_status": {"all_engines": {"running": True}},
        "local_time": {"day_of_year": 172, "time_in_24_hours": 12.0},
        "weather": isa_weather(LAT, LON, 0.0, temp_c),
    })
    time.sleep(3)
    apply_overrides(xp)


OVERRIDES: dict[str, float] = {}   # acf datarefs to force after each flight start (live tuning)


def apply_overrides(xp: XP):
    for name, val in OVERRIDES.items():
        if "[" in name:
            base, idx = name.rstrip("]").split("[")
            xp.set(base, val, index=int(idx))
        else:
            xp.set(name, val)


def isa_density(alt_m: float) -> float:
    T = 288.15 - 0.0065 * alt_m
    return 1.225 * (T / 288.15) ** 4.2559


def config(L: Live, *, throttle, rpm, gear_down=0, flaps=0.0, mixture=1.0):
    L.set(throttle=throttle, prop_rad=rpm_rad(rpm), gear_down=gear_down, flap_handle=flaps,
          mixture=mixture, trim=0.0)


def summary(rows, keys=("ias", "tas", "vs", "alt", "theta", "alpha", "elev", "rud", "beta", "rpm", "mp", "pwr")):
    n = len(rows)
    out = {}
    for k in keys:
        v = [r[k] for r in rows if k in r]
        if v:
            out[k] = sum(v) / len(v)
    if "tas" in out:
        out["tas_kt"] = out.pop("tas") / KT
    if "pwr" in out:
        out["hp"] = out.pop("pwr") / 745.7
    if "alt" in out:
        out["alt_ft"] = out.pop("alt") / FT
    out["n"] = n
    return {k: round(v, 2) for k, v in out.items()}


def save(name, data):
    LOGDIR.mkdir(parents=True, exist_ok=True)
    (LOGDIR / f"{name}.json").write_text(json.dumps(data, indent=1, default=float))


# --------------------------------------------------------------------------- tests
def test_trim(xp):
    """Level flight at 1000 m, 2450 rpm, check trim, stability and rudder sign."""
    start_air(xp, 1000, 115)
    L = Live(xp)
    p = Pilot(L, 180)
    config(L, throttle=0.75, rpm=2450)
    rows = [p.step("alt", 1000) for _ in range(450)]
    res = summary(rows[-150:])
    print("trim @1000 m, throttle .75, 2450 rpm:", res)
    save("trim", {"result": res, "log": rows[::5]})
    L.close()
    return res


def test_vmax(xp, alt_m=300):
    start_air(xp, alt_m, 145)
    L = Live(xp)
    p = Pilot(L, 180)
    config(L, throttle=1.0, rpm=2700)
    rows = [p.step("alt", alt_m) for _ in range(1200)]
    res = summary(rows[-200:])
    print(f"Vmax @{alt_m} m, full throttle 2700 rpm:", res, "(target ~143 kt TAS)")
    save("vmax", {"result": res, "log": rows[::5]})
    L.close()
    return res


def test_cruise(xp, alt_m=1000, hp_target=135.0):
    """Level at alt with 2450 rpm, throttle adjusted to hp_target."""
    start_air(xp, alt_m, 120)
    L = Live(xp)
    p = Pilot(L, 180)
    thr = 0.75
    config(L, throttle=thr, rpm=2450)
    rows = []
    for i in range(900):
        r = p.step("alt", alt_m)
        rows.append(r)
        if i % 20 == 0 and i > 50:
            thr = clamp(thr + 0.002 * (hp_target - r["pwr"] / 745.7), 0.2, 1.0)
            L.set(throttle=thr)
    res = summary(rows[-200:])
    res["throttle"] = round(thr, 3)
    print(f"cruise @{alt_m} m, 2450 rpm, {hp_target} hp:", res, "(target 127-134 kt TAS)")
    save("cruise", {"result": res, "log": rows[::5]})
    L.close()
    return res


def test_climb(xp, lean=False):
    """Short full-power climbs at each AFM table altitude, at the AFM climb speed.

    Above 5000 ft the mixture is leaned for best power (AFM: RICH below 5000 ft above 75%)."""
    # (band start m, KIAS, AFM fpm interpolated to the band centre alt+125 m)
    table = [(300, 83, 745), (1000, 81, 643), (2000, 79, 494), (3000, 78, 350)]
    bands = {}
    for alt, v, afm in table:
        start_air(xp, alt - 100, v)
        L = Live(xp)
        p = Pilot(L, 180)
        config(L, throttle=1.0, rpm=2700)
        rows, mix, last_pwr = [], 1.0, 0.0
        for i in range(800):
            r = p.step("speed", v)
            rows.append(r)
            if lean and alt > 1524 and i % 25 == 0 and i > 50 and mix > 0.4:
                if r["pwr"] >= last_pwr:          # still gaining power: keep leaning
                    last_pwr = r["pwr"]
                    mix -= 0.03
                else:
                    mix += 0.03                   # past best power: step back and stop
                    mix = -mix                    # sentinel: freeze
                L.set(mixture=abs(mix))
                if mix < 0:
                    mix = 0.0
            if r["alt"] > alt + 260:
                break
        sel = [x for x in rows if alt <= x["alt"] <= alt + 250 and abs(x["ias"] - v) < 3]
        b = summary(sel or rows[-150:], ("ias", "vs", "pwr", "rpm", "mp", "theta", "alpha"))
        b["afm_fpm"] = afm
        bands[alt] = b
        print(f"  climb {alt:5d} m @ {v} KIAS: VS {b.get('vs')} fpm (AFM {afm}), {b.get('hp')} hp, MP {b.get('mp')}, n={b['n']}")
        L.close()
    save("climb", {"result": bands})
    return bands


def test_stall(xp, flaps=0.0, label="clean"):
    """Classic 1-g stall: idle, hold altitude so the speed bleeds off (~1 kt/s), wings level.

    Stall = altitude can no longer be held (sink > 400 fpm with stick > 60% aft), a nose drop,
    or full aft stick held. Reports min IAS and the 1-g equivalent (IAS * sqrt(1/n))."""
    start_air(xp, 1500, 80)
    with Live(xp) as L:
        p = Pilot(L, 180)
        config(L, throttle=0.0, rpm=2700, flaps=flaps, gear_down=1 if flaps else 0)
        p.allow_upset = True
        rows = [p.step("speed", 78) for _ in range(60)]          # settle
        alt0 = L.vals["alt"]
        why, max_theta, t_full = "timeout", -90.0, 0
        for i in range(900):
            r = p.step("alt", alt0)
            rows.append(r)
            max_theta = max(max_theta, r["theta"])
            t_full = t_full + 1 if r["elev"] > 0.97 else 0
            if t_full >= 15:
                why = "full aft stick"
                break
            if r["vs"] < -400 and r["elev"] > 0.6:
                why = "cannot hold altitude"
                break
            if r["theta"] < max_theta - 6 and r["elev"] > 0.3:
                why = "nose drop"
                break
            if abs(r["phi"]) > 30:
                why = "wing drop"
                break
        tail = rows[60:]
        k = min(range(len(tail)), key=lambda j: tail[j]["ias"])
        m = tail[k]
        sw = next((x["ias"] for x in tail if x.get("stallwarn")), None)
        res = {"min_ias": round(m["ias"], 1), "g_at_min": round(m["g"], 2),
               "vs_1g": round(m["ias"] / math.sqrt(max(m["g"], 0.3)), 1), "end": why,
               "stall_warn_at": sw and round(sw, 1), "alpha_at_min": round(m["alpha"], 1),
               "cl_at_min": round(m["cl"], 2), "elev_at_min": round(m["elev"], 2)}
    print(f"stall {label} (AFM IAS clean 59 / T-O 57 / down 54):", res)
    save(f"stall_{label}", {"result": res, "log": rows[::2]})
    return res


def test_glide(xp):
    start_air(xp, 2000, 81)
    L = Live(xp)
    p = Pilot(L, 180)
    config(L, throttle=0.0, rpm=2700, mixture=0.0)   # engine off, prop windmilling at fine pitch
    rows = [p.step("speed", 81) for _ in range(700)]
    res = summary(rows[-300:], ("ias", "tas", "vs", "alt", "theta", "alpha", "beta", "rud", "rpm", "cl", "cd"))
    res["L_D"] = round(res["tas_kt"] * KT / (-res["vs"] * FT / 60), 1)
    print("glide (AFM 81 KIAS, L/D ~11):", res)
    save("glide", {"result": res, "log": rows[::5]})
    L.close()
    return res


def test_takeoff(xp):
    """Runway start, T/O flap, full power, rotate at 60 KIAS, climb at 65 KIAS to 50 ft."""
    xp.new_flight({
        "aircraft": {"path": SAFIR},
        "runway_start": {"airport_id": "EFTU", "runway": "08"},
        "weight": safir_weight(),
        "engine_status": {"all_engines": {"running": True}},
        "local_time": {"day_of_year": 172, "time_in_24_hours": 12.0},
        "weather": isa_weather(60.514, 22.263, 0.0, 15.0),
    })
    time.sleep(4)
    apply_overrides(xp)
    L = Live(xp)
    s = L.wait()
    hdg = s["psi"]
    p = Pilot(L, hdg)
    p.theta_base = s["theta"]
    config(L, throttle=0.0, rpm=2700, flaps=0.5, gear_down=1)
    L.set(brakes=0.0)
    for _ in range(30):
        p.step("theta", s["theta"], bank=0)
    x0, z0, agl0 = L.vals["x"], L.vals["z"], L.vals["agl"]
    L.set(throttle=1.0)
    rows, lift_off, d50 = [], None, None
    for i in range(1200):
        r = L.vals
        if r["ias"] < 60 and r["onground"]:
            rec = p.step("theta", r["theta"], bank=0)      # hold attitude (nose wheel down)
            p.L.set(pitch=-0.1)
        else:
            rec = p.step("speed", 65, bank=0)
        rows.append(rec)
        d = math.hypot(rec["x"] - x0, rec["z"] - z0)
        if lift_off is None and not rec["onground"]:
            lift_off = (round(d), round(rec["ias"], 1))
        if rec["agl"] - agl0 > 15.24:
            d50 = round(d)
            break
    res = {"liftoff_m_ias": lift_off, "dist_to_50ft_m": d50,
           "ground_pitch_deg": round(s["theta"], 2)}
    print("takeoff (AFM SL +15C: 630 m to 50 ft; T/O safety speed 65 KIAS):", res)
    save("takeoff", {"result": res, "log": rows[::2]})
    L.close()
    return res


TESTS = {"trim": test_trim, "vmax": test_vmax, "cruise": test_cruise, "climb": test_climb,
         "stall": lambda xp: [test_stall(xp, 0.0, "clean"), test_stall(xp, 0.5, "takeoff"),
                              test_stall(xp, 1.0, "landing")],
         "stall_clean": lambda xp: test_stall(xp, 0.0, "clean"),
         "stall_flaps": lambda xp: [test_stall(xp, 0.5, "takeoff"), test_stall(xp, 1.0, "landing")],
         "glide": test_glide, "takeoff": test_takeoff}

if __name__ == "__main__":
    xp = XP()
    args = sys.argv[1:]
    for a in [a for a in args if "=" in a]:
        k, v = a.split("=", 1)
        OVERRIDES[k] = float(v)
    names = [a for a in args if "=" not in a] or ["trim"]
    if names == ["all"]:
        names = ["trim", "vmax", "cruise", "climb", "stall", "glide", "takeoff"]
    results = {}
    for n in names:
        try:
            results[n] = TESTS[n](xp)
        except Upset as e:
            print(f"{n}: ABORTED - {e}")
            results[n] = {"aborted": str(e)}
    save("summary_" + "_".join(names), results)
