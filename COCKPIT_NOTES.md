# Cockpit notes (Finnish Air Force 91D, SF-8 at K-SIM museum — photos in reference/photos/cockpit_SF-8_K-SIM_0*.jpg)

Layout: the panel is not one flat sheet but separate raised sections on a black (worn, primer showing) backboard
with a rolled coaming lip along its top. Blue-grey crinkle-finish flight panels stand ~45 mm proud, with rounded
front edges, soft round bosses between the instruments and four chrome dome screws each; the instruments sit
recessed in round openings. The engine panel between them stands ~25 mm further back. Below it a switch box;
under the flight panels a light-grey lower panel carrying the radio sub-panel (ADF + radio compass), carb heat and
fuel selector, the throttle quadrant (tall curved housing, KAASU), the ignition box, the black brake / heat box and
an off-white cover (no-smoking placard, piano hinge). Gear-down lamp unit between the left flight and engine panels,
magnetic compass on the coaming. Labels in Finnish. Depths and outlines: `tools/cockpit_spec.py` (PANELS, D_*).

Left/right flight panels (each, 2 rows x 3):
- ILMANOPEUS (airspeed), knots x10: 10–40 ("KNT")          - attitude indicator (artificial horizon)
- KAARTAA / KALLISTUU (turn & slip, "Kallistuu" ball)        - KORKEUS altimeter, km (0–4 km in 1 km, metres window)
- GYROSYN COMPASS (heading, aircraft symbol)                  - VARIOMETRI m/s: NOUSEE (climb) / LASKEE (descend) 0–20
Centre engine panel:
- RPM x100 (0–35) with hour meter                             - BENS. fuel gauges, two small (left/right, LITR)
- ÖLJY: oil temp °C (40–120) + pressure kp/cm² (1–7)           - AHTOPAINE manifold pressure, ata (0.5–1.5)
- IMUILMAN LÄMPÖ carb air temp °C (−40…+60)                    - SYL. LÄMPÖ cylinder temp °C (100–300)
- "PA-PAINE PIENI" (low fuel pressure) warning light
- Placard: "JOS AHTOPAINE ON ALLE 0,5 ATA, VÄLTÄ KIERROSLUKUALUETTA 2250–2550 r/min"
  (if MP < 0.5 ata avoid 2250–2550 rpm)
Switch row: LENTOVALOT (nav lights: JATK/VILKKU), AS.VALO (signal), LASKUVALO VAS/OIK (landing lights L/R),
  OHJ.VALO, PITOT LÄMPÖ VAS/OIK, GYROSYN KOMP, GENERAATTORI, AKKU, AS.VALO LENTOV., TAULUN PA-MITTARI, LAS.TEL.VAROIT.
Lower: magneto 0–M1–M2–M1+M2, TASAVIRTA (DC master), KÄYNNISTYS (starter), LEAR ADF radio + RADIO COMPASS (RMI),
  FLUX-VALVE switch, POLTTOAINE fuel selector (VAS. SÄIL. 80 L / OIK. SÄIL. 80 L / off), throttle quadrant (KAASU),
  carb heat (SUUTTIMEN IMUILMA), ENGINE PRIMER, PYSÄKÖINTIJARRU VEDÄ (parking brake), OHJAAMON LÄMMITYS (cabin heat),
  TUULILASIN LÄMMITYS (windshield heat), RAITIS ILMA (fresh air), LASKUTELINE LUKITTU ALAS (gear down light),
  KOEKYTKIN VERKKO / VARA-AKKU, "TUPAKOINTI KIELLETTY".

Artificial horizons are vacuum gyros (X-Plane's `*_vacuum_*` datarefs): they tumble past their limits in
aerobatics, as the real ones do. Each has a caging knob below right (photo SF-8), clickable: cage
(`sim/instruments/ah_cage` / `_copilot`), then uncage in straight-and-level flight to re-erect it.
