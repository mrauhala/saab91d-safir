"""Tiny client for the X-Plane 12 local web API (REST, v3) — enough to script flight tests."""
from __future__ import annotations

import json
import urllib.error
import urllib.parse
import urllib.request

BASE = "http://localhost:8086/api"


class XPError(RuntimeError):
    pass


def _req(method: str, path: str, body=None, timeout: float = 10.0):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(BASE + path, data=data, method=method,
                                 headers={"Accept": "application/json", "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            raw = r.read()
    except urllib.error.HTTPError as e:
        raise XPError(f"{method} {path}: HTTP {e.code} {e.read().decode(errors='replace')}") from None
    return json.loads(raw) if raw.strip() else None


class XP:
    def __init__(self):
        self._ids: dict[str, int] = {}
        self._cmds: dict[str, int] = {}

    # ---- datarefs
    def dref_id(self, name: str) -> int:
        if name not in self._ids:
            q = urllib.parse.urlencode({"filter[name]": name})
            res = _req("GET", f"/v3/datarefs?{q}")["data"]
            if not res:
                raise XPError(f"unknown dataref {name}")
            self._ids[name] = res[0]["id"]
        return self._ids[name]

    def get(self, name: str, index: int | None = None):
        path = f"/v3/datarefs/{self.dref_id(name)}/value"
        if index is not None:
            path += f"?index={index}"
            return _req("GET", path)["data"][0]
        return _req("GET", path)["data"]

    def set(self, name: str, value, index: int | None = None) -> None:
        path = f"/v3/datarefs/{self.dref_id(name)}/value"
        if index is not None:
            path += f"?index={index}"
        _req("PATCH", path, {"data": value})

    def many(self, names: list[str]) -> dict:
        return {n: self.get(n) for n in names}

    # ---- commands
    def cmd(self, name: str, duration: float = 0.0) -> None:
        if name not in self._cmds:
            q = urllib.parse.urlencode({"filter[name]": name})
            res = _req("GET", f"/v3/commands?{q}")["data"]
            if not res:
                raise XPError(f"unknown command {name}")
            self._cmds[name] = res[0]["id"]
        _req("POST", f"/v3/command/{self._cmds[name]}/activate", {"duration": duration})

    # ---- flights
    def new_flight(self, init: dict) -> None:
        self._ids.clear()   # dataref ids may change with a new aircraft
        res = _req("POST", "/v3/flight", {"data": init}, timeout=120)
        if res and res.get("error_code") not in (None, "success"):
            raise XPError(str(res))

    def patch_flight(self, init: dict) -> None:
        _req("PATCH", "/v3/flight", {"data": init})


SAFIR = "Aircraft/Saab 91D Safir/Saab 91D Safir.acf"


def isa_weather(lat: float, lon: float, elev_m: float = 0.0, temp_c: float = 15.0) -> dict:
    return {
        "definition": {
            "latitude_in_degrees": lat, "longitude_in_degrees": lon, "elevation_in_meters": elev_m,
            "visibility_in_kilometers": 60, "temperature_in_degrees_celsius": temp_c,
            "altimeter_setting_in_hpa": 1013.25, "clouds": [], "wind": [],
        },
        "vertical_speed_in_thermal_in_feet_per_minute": 0, "wave_height_in_meters": 0,
        "wave_direction_in_degrees": 0, "terrain_state": "dry",
        "variation_across_region_percentage": 0, "evolution_over_time_enum": "static",
    }


def safir_weight(front_kg: float = 200, rear_kg: float = 140, bag_kg: float = 0, fuel_kg: float = 115.2) -> dict:
    return {"payload_weight_in_kilograms": [front_kg, rear_kg, bag_kg],
            "fueltank_weight_in_kilograms": [fuel_kg / 2, fuel_kg / 2]}
