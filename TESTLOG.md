# Flight-test log (X-Plane 12.4.3, automated via `tools/flighttest.py`)

All runs at 1205 kg (2 front + 140 kg rear + full fuel), ISA, no wind, unless noted.

## 2026-11-24 — v1 (RV-10 template, stock airfoils 23016/23012/2412)

| Test | Result | AFM / target | Notes |
|---|---|---|---|
| Ground attitude | 7.8° nose-up | ≈6–7° (3-view) | OK |
| Trim, 1000 m, 2450 rpm, 100 hp | elevator ≈ −0.1, stable | — | OK |
| Vmax, 300 m, body Cd 0.046 | ≈185 kt TAS (still accelerating) | ≈143 kt | drag far too low (CD0 ≈ 0.015) |
| Vmax, 300 m, body Cd 0.19 | 141.8 kt TAS | ≈143 kt | |
| Cruise 1000 m, 2450 rpm, 135 hp (body Cd 0.183) | 132.2 kt TAS, MP 26.0" | 127–134 kt | OK |
| Stall clean | 57.7 KIAS (crude test) | 59 | |
| Glide, engine off | L/D 4.5 | ≈11 | far too draggy — investigate |
| Climb / takeoff | aborted (roll upsets) | 800 fpm / 630 m | caused by the bug below |

**Bug found:** the right horizontal stabiliser (`_wing/9`) still had the RV-10's geometry and
position (Sta ≈3900, invisible) — asymmetric tail. Fixed in `build_acf.py` (8/9 now mirror).

Lessons:
- X-Plane does **not** re-read the .acf on a new flight with the same aircraft; use the command
  `sim/operation/reload_aircraft_no_art` after rebuilding, or tune live via datarefs
  (e.g. `sim/aircraft/bodies/acf_fuse_cd`).
- REST dataref calls cost ~26 ms each (one per frame); the test pilot uses the WebSocket stream (10 Hz).
- Live part arrays (`sim/aircraft/parts/*`) are indexed with props first: index 8 = `_wing/0`.

## v2 — custom airfoils (NACA 23018 root → 4412 tip, NeuralFoil, transition at 20% chord), tail fixed

Also: fin root lowered to the tail cone (y 0.28 m), body Cd 0.183. Test-pilot fixes: damped,
q-scaled rudder loop (the old one caused ±30° sideslip in the glide), 3 s settle after air
starts, 1-g level-deceleration stall test.

| Test | X-Plane | AFM / target | |
|---|---|---|---|
| Vmax, 300 m, 2700 rpm | 143.0 kt TAS (CD ≈ 0.036 at CL 0.27) | ≈143 kt | ✔ |
| Cruise 1000 m, 2450 rpm, 135 hp | 131.8 kt TAS, MP 26.0" | 127–134 kt | ✔ |
| Climb, full rich, ≈400 m | 795 fpm @ 83 KIAS, 169 hp | 745 | +7% |
| Climb ≈1100 m | 669 fpm @ 81 | 643 | +4% |
| Climb ≈2100 m | 521 fpm @ 79 | 494 | +5% |
| Climb ≈3100 m | 380 fpm @ 78 | 350 | +9% |
| (climb leaned above 5000 ft) | 589 / 458 fpm at 2100 / 3100 m | 494 / 350 | AFM was evidently flown rich |
| Stall clean, 1 g | 59.9 KIAS, α 16.7°, ~full aft stick | 59 | ✔ |
| Stall T/O flap, 1 g | 56.3 KIAS | 57 | ✔ |
| Stall landing flap, 1 g | 55.7 KIAS | 54 (≈57 CAS per AFM calibration) | ✔ |
| Stall warning (AoA 10°) | 66 / 58.8 / 56.6 kt | — | late with flaps |
| Glide, engine off, 81 KIAS | L/D 10.0 | ≈11 | −9% |
| Take-off EFTU, T/O flap, rotate 60 | lift-off 365 m @ 62 KIAS, 50 ft at 619 m | 630 m | ✔ |

To do: landing-distance test (AFM 550 m), ground attitude re-check (10.2° seen at EFTU vs 7.8°
earlier), SL climb slightly strong, glide slightly steep, stall-warning AoA with flaps.
