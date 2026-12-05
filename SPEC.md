# Saab 91D Safir — build spec for X-Plane 12

Sources (in `reference/`):
- **AFM** — *Aeroplane Flight Manual, Saab 91D Safir*, Issue 1 May 1958, Rev 1 Sept 1959 (`AFM91D_i1r1.pdf`).
  Scanned; page 7.2 is missing from the scan; pp. 16–19 are blank forms.
- **TCDS** — Kungl. Luftfartsstyrelsen *Aircraft Specification 8B/59*, 14 Oct 1959 (`8b-59.pdf`).
- **3-view** — AFM p. 4, rendered at 400 dpi as `reference/threeview-04.png`.
- Airfoils (root NACA 23018, tip NACA 4412) from Lednicer, *Incomplete Guide to Airfoil Usage* (via Wikipedia).
- Vmax / cruise from public sources (Wikipedia, all-aero): 265 km/h max, 235–248 km/h cruise.

## Coordinate system (X-Plane reference point)

- Longitudinal **z = 0 at TCDS datum Sta 0** (≈ 25 mm behind the spinner tip; datum is 2670 mm ahead of
  the main-spar bolt). Aft positive. "Sta" below is TCDS station in mm.
- Vertical **y = 0 at the thrust line**. The fuselage base plane is ~60 mm above it and parallel.
- Lateral x, right positive. X-Plane .acf lengths are in **feet**.

## Data (✔ = from documents, ≈ = measured from 3-view, ? = assumption)

| Item | Value | |
|---|---|---|
| Span | 10.60 m | ✔ |
| Length | 8.03 m | ✔ |
| Height (static) | 2.20 m | ✔ |
| Wing area | 13.6 m² (measured trapezoid: 13.48) | ✔ / ≈ |
| MAC | 1365 mm, LE at Sta 2140 (measured: 1349 mm, Sta 2130) | ✔ / ≈ |
| Wing root chord (at CL, extrapolated) | 1.814 m | ≈ |
| Wing tip chord (trapezoid at 5.30 m) | 0.730 m | ≈ |
| LE sweep / ¼-chord sweep | 4.6° / 1.7° aft | ≈ |
| Main spar | straight, Sta 2670 | ✔ |
| Dihedral | 5° | ✔ (3-view) |
| Wing incidence, root | 4° to base plane | ✔ (3-view) |
| Washout | 2° (tip 2°) | ? |
| Airfoils | root NACA 23018, tip NACA 4412 (v1 uses 23016 → 23012 → 2412) | ✔ / ? |
| Flaps | split, all metal, 17° T/O, 43° landing, span ≈ 0.62–2.75 m, ≈20% chord | ✔ / ≈ |
| Ailerons | span ≈ 2.76–5.15 m, ≈28% chord, fabric covered | ≈ |
| Tailplane | span 3.00 m, root chord ≈1.06 m, tip ≈0.80 m, incidence 2° to base plane | ✔ / ≈ |
| Elevator | ≈45% chord | ≈ |
| Fin + rudder | root chord ≈1.36 m, tip ≈0.89 m, height ≈1.06 m above fuselage top; rudder ≈55% chord | ≈ |
| Fuselage max width | ≈1.24 m (cabin) | ≈ |
| Engine | Lycoming O-360-A1A, carburettor, 180 hp @ 2700 (T/O), 135 hp @ 2450 (normal) | ✔ |
| Propeller | Hartzell HC-92ZK-8D / 8447-12A (15° range) or McCauley 2D36C14 / 78KM4 (18° range), constant speed, 2 blades | ✔ |
| Prop diameter | ≈1.88 m (max permissible 2.08 m) | ≈ / ✔ |
| Prop plane | Sta ≈ 250 | ≈ |
| Thrust line | 60 mm below base plane | ✔ (3-view) |
| Gear | retractable tricycle; wheelbase 1580*, track 1780* | ✔ |
| Nose wheel | 380×150 tyre, arm 1425 | ✔ |
| Main wheels | 600×6 (or 700×6), arm 2935 | ✔ |
| Gear legs (X-Plane) | `_leg_len` = attach point to axle, fully extended: nose 0.68, mains 0.54 m; the 3D oleos extend to that and follow `tire_vertical_deflection_mtr`, so the tyres stay on the ground at any load | |
| Static attitude | ≈ 6° nose-up on the ground (wing ≈ 10° AoA on ground) | ≈ |
| Empty weight | 720–780 kg (v1: 750 kg) | ✔ |
| MTOW | 1205 kg normal, 1110 kg aerobatic | ✔ |
| CG limits | fwd Sta 2208 (≤830 kg) → 2278 (1110) → 2409 (1205); aft Sta 2510 | ✔ |
| Empty CG | Sta 2250 | ? |
| Seats | front 2× Sta 2445, rear 2× Sta 3500 (max 100 kg each), baggage Sta 3950 (max 20 kg) | ✔ |
| Fuel | 160 L in 2 flexible wing tanks, Sta 2450 | ✔ |
| Oil | 7.6 L, Sta 780 | ✔ |
| Load factors | +5.1 / −2.55 at 1205 kg; +6 / −3 at 1050 kg | ✔ |

## Speeds (IAS)

| | kt | km/h | |
|---|---|---|---|
| Vso (flaps down, idle, 1205 kg) | 54 | 100 | ✔ |
| Vs1 (clean) | 59 | 110 | ✔ |
| Vs (T/O flap) | 57 | 105 | ✔ |
| Take-off safety speed (1205 kg) | 65 | 119 | ✔ |
| Vx (≈ T/O safety − 5 mph) | 60 | 111 | ✔ derived |
| Vy (SL) | 83 | 154 | ✔ |
| Best glide, clean | 81 | 150 | ✔ |
| Approach | 73 | 135 | ✔ |
| Vfe (lowering) / flying with full flap | 86 / 83 | 159 / 153 | ✔ |
| Vlo / Vle | 95 / 120 | 175 / 220 | ✔ |
| Vno | 140 | 260 | ✔ |
| Vne | 185 | 342 | ✔ |
| Max crosswind | 16.5 | 30 | ✔ |

## Performance targets (1205 kg, ISA)

- Climb (flaps up): SL 800 fpm @ 83 kt; 3300 ft 660 fpm; 6500 ft 510 fpm; 9900 ft 365 fpm.
- Climb in T/O configuration: 590 fpm (flight test, TCDS note 4).
- Stall (idle): clean 59 kt, T/O flap 57 kt, full flap 54 kt; 30° bank +5 kt, 60° bank +25 kt.
- T/O distance to 50 ft, SL, +15 °C, flap T/O: 630 m (2060 ft). Grass +7%.
- Landing from 50 ft, SL, +15 °C, flap down, 73 kt approach: 550 m (1800 ft).
- Glide (prop windmilling, clean, 81 kt): 11 km per 1000 m → L/D ≈ 11.
- Vmax ≈ 265 km/h (143 kt); cruise 235–248 km/h (127–134 kt TAS). Ceiling ≈ 4600–5000 m.

## Engine limits

- RPM: green 1900–2700, red 2700, max overspeed 2750.
- Oil temp: green 10–118 °C, red >118 °C. Oil pressure: green 60–85 psi.
- Fuel pressure warning light below 0.5 psi.
- Mixture RICH below 5000 ft above 75% power.

## Open questions

- Gear actuation (hydraulic/electric/manual?), nose-wheel steering vs castoring. Retraction direction ≈ from the
  AFM three-view (dashed): main wheels retract inward and lie flat under the cabin floor at ≈ Sta 2870, x ±0.28;
  nose wheel assumed to retract aft (?).
- Control-surface deflections (not in AFM).
- Exact washout; empty CG; electrical system voltage.
- Cockpit layout and instrument panel (needs photos).
