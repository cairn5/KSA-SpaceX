# Starbase Pad A: modelling spec

Research of 2026-11-27 (public sources, photos, OpenStreetMap traces, KSA's own landmark). Numbers used by sb_common.SPEC.

## 1. Reconciled real-world dimension table (model target: Pad A / OLIT-1, 2023-2025 "Flight 5" configuration)

Frame used below: origin = OLM centre at grade (= KSA landmark `Starbase OLM A`), heights above grade.

| # | Item | Best value | Range / notes | Confidence | Sources |
|---|---|---|---|---|---|
| 1 | Tower steel height (roof) | **143 m** (469 ft) | photo check 142 m | verified-multiple | FAA OE filing via OSM way 968227813 `height=143`; Teslarati half-height article; real-photos.md |
| 2 | Tower overall incl. mast | **146 m** (479-480 ft) | FAA says 10 ft rod. In the 2023 photo I measure the mast at ~6 m above the roof (170 px against 3815 px for 143 m), so the mast was probably changed later. Model a 3-6 m mast | verified-multiple (146), estimate (mast) | FAA PEA 2022 s.2.1.4.3; Wikipedia Starbase; Guinness; my crop `recon/fs_top_grid.png` |
| 3 | Pad B tower | 144.5 m (474 ft) | base ~1.5 m taller | single-source | OSM way 1207227015; fandom via FAA OE 619969843; NSF 2025-08 |
| 4 | Tower plan | **12.2 m square** (outer column faces) | T1 OSM 11.96/12.84/12.24/12.58; T2 11.5-11.6; photo 11.4-12.6 | estimate-from-photos (3 independent methods agree) | OSM 968227813/1207227015; real-photos.md |
| 5 | Tower plan rotation (Pad A) | faces at az **35 / 125 deg**; corner toward mount (bearing ~80-87 deg) | ±5 deg | verified-multiple | OSM geometry (computed here) + NSF 2021-10 + Teslarati |
| 6 | Corner columns | box ~1.6-1.8 m | | estimate-from-photos | real-photos.md (Tower_and_Booster.jpg) |
| 7 | Sections | **9**: concrete base + first steel to ~32 m (2 sections), 6 prefabs × ~18 m, roof/crown ~3 m (137-143 m, cantilevered over the carriage corner) | X-braced bays ~6 m, 3 per module | single-source (heights), verified (count) | Teslarati half-height; Wikipedia; NSF 2021-10; OSM part 1015326398 (min_height 137) |
| 8 | Tower centre → OLM centre | **32 m, bearing 87 deg** (tower is due west of the mount) | ±1.5 m. Pad B: 31.0 m | estimate-from-photos, multi-source consistent | KSA landmark vs OSM (this file, item 0.2); OSM 1486752423 (Pad B) |
| 9 | Front corner → booster axis | ~23 m | half diagonal 8.6-8.8 m | estimate | derived from 4 + 8 |
| 10 | Arm hinge position | both hinges ~1.5-3 m outboard of the front corner, ~0.7 m apart, vertical axes | | estimate-from-photos | OSM 1529212439 / 1540152646 |
| 11 | Hinge → booster axis | **21.5 m** | both towers | estimate-from-photos | OSM |
| 12 | Arm length, Pad A original | **~36 m tip to tower** (≈35 m hinge to tip); tips reach ~13 m beyond the booster axis ("extend beyond the OLM") | | single-source, consistent with OSM + NSF "10 m shorter" | Teslarati catch-arm-installation (fetched); fandom Chopsticks |
| 13 | Arm length, Pad 2 / cut Pad A | ~25.6-26 m hinge to tip | | verified-multiple | OSM 1540152640-652; NSF 2025-08, 2026-05 |
| 14 | Arm planform | triangular root frame hinge → ~9.5 m out, then a straight catch beam ~3.9 m wide (16 m long on Pad 2, ~26 m on the original Pad A) | | estimate-from-photos | OSM |
| 15 | Arm truss depth | **~7 m** at root | 6.6-7.4 m measured; Teslarati "5-10 m tall" | estimate-from-photos | real-photos.md |
| 16 | Catch-beam inner gap | traced (parked) **11.5-11.9 m**; closed for catch ~9.6-10.2 m (pin span ~10.5-11.5 m) | | estimate | OSM; real-chopsticks.md |
| 17 | Arm swing range | **no published figure**. With co-located hinges at 21.5 m: closing 1.2 m per side ≈ 3 deg; opening 5 m per side ≈ 13 deg; stacking slew in unison ≈ 45 deg. Suggest per-arm −10..+60 deg | the "113 deg" fan figure is unverified, and is probably the angle between fully open arms | guess | Teslarati stacking (45 deg slew); geometry here |
| 18 | Arm drive | Pad A: hydraulic linear rams; Pad 2: electromechanical. Independent per arm | | verified-multiple | Wikipedia; NSF 2021-10, 2026-04/05 |
| 19 | Carriage | rides 12 guide blocks/skates on rails on **3 of 4 legs** (front corner + both neighbours); height not published, 15-25 m guessed | | verified (rails), guess (height) | Teslarati (fetched); Universe Today |
| 20 | Carriage / arm vertical travel | arms seen down to **~30 m** AGL (Mar 2023), working up to **~130-135 m** | | estimate-from-photos | real-photos.md; Teslarati S20 stack |
| 21 | Hoist | drawworks at base (Pad A back-left, dead spool back-right), crown block in the roof, travelling block on the carriage; 5 falls (Pad A), 6 falls / 700 US t (Pad 2) | | single-source (NSF) | NSF 2025-08, 2021-10 |
| 22 | Speeds | stacking lift 0.07-0.1 m/s average; arm close 5-15 deg/s (guess); hoist top speed unknown | | estimate / guess | Teslarati S20 stack timing |
| 23 | SQD (ship QD) arm | at **~89-92 m** AGL (= deck 20 + B7 69 m; photo agrees), ~18-20 m long, ~60 deg swing (fan) | | estimate | my photo read; real-tower.md |
| 24 | OLM deck (top of ring) | **~20 m** (19.8) | 19.5-20.6 | verified-multiple | FAA PEA "65 ft"; my measurement (two crops); mount agent 19.5; fandom "~20m". Photos agent 21.5 rejected |
| 25 | OLM ring underside | ~15 m clear | 15-15.3 | estimate-from-photos | mount agent; my crop |
| 26 | OLM ring outer diameter | **~17 m** | 16-18 | estimate-from-photos | my measurement 553 px / 9 m booster 279-293 px; mount agent 17 m. Photos agent 20 m rejected (Morethan3D 19.8 m probably includes the hood/stair) |
| 27 | OLM opening | ~10 m | Pad B traced 10.8 m | estimate | OSM 1486752423 |
| 28 | Ring band / table depth | 2.6 m clad band, 4.5-5 m total | | estimate-from-photos | mount agent |
| 29 | OLM legs | **6**, round steel + concrete, splayed (lean inward), later clad as tapered trapezoids ~3.7 m (top) to ~4-4.4 m (foot); feet ~19-20 m across | | verified (count), estimate (size) | NSF 2021-10; Wikipedia; my crop |
| 30 | Clamps / table | 20 hold-down clamps (18 deg spacing), table 370 t | | verified-multiple | NSF 2021-10; Wikipedia |
| 31 | BQD hood (Pad A) | ~5.3 m wide, ~11 m tall, top ~24 m AGL, on the tower side of the ring, off the tower–mount axis; stair tower below | | estimate-from-photos | my crop `dl/img/olm_crop.jpg` |
| 32 | Deluge plate | at grade under the mount, ~22 m across (unpublished) | | guess | mount agent |
| 33 | Super Heavy | 9 m dia; 69 m (no HSR, B7), 71 m (Block 1/2 with vented ring), 72.3 m (Block 3) | | verified-multiple | Wikipedia SpaceX Super Heavy |
| 34 | Booster base on mount | ~18.5-20 m AGL (bells hang inside the opening) | | estimate | mount agent |
| 35 | Catch pins (Block 1/2) | two pins at 90 deg to the tower direction, just under the grid fins: **~61-65 m above the booster base**. On B7 the grid-fin centre is ~2.6 m below the top (my photo read) | | estimate-from-photos | NSF Flight 5 (via extract); my crop; Wikipedia ("hardpoints between the grid fins") |
| 36 | Catch pins (Block 3) | on the port and starboard grid fins (90/90/180 layout), "lower on the vehicle"; height unknown | | single-source | Wikipedia; NextBigFuture |
| 37 | Catch station on the arms | all 3 booster catches were on the **inner part** of the arms, nearer the tower than the mount axis | | verified-multiple | NSF 2026-05; Space Explored 2025-07 |

### Conflicts resolved
- OLM deck 19.5-19.8 (mount) vs 21.5 (photos): **20 m**, see 0.1.
- Ring OD 17 (mount) vs 20 (photos): **17 m**, see 0.1.
- Tower → mount 22-30 (mount) / 26-33 (photos) / 30-32 (tower): **32 m at 87 deg**, see 0.2.
- Corner-on (tower agent) vs face-on (photos agent): **corner-on**, see 0.3.
- Arm length 36 (chopsticks, tower) vs 30-32 (photos): **36 m tip to tower**, see 0.5.
- Sections "~15 m average" (photos) vs "32 + 6×18 + 3" (tower): same 9 sections. The second breakdown fits the Teslarati
  heights; the first is only 143/9.
- Mast 3 m (FAA) vs ~12 m (photos agent): 2023 imagery shows ~6 m. Use 3-6 m. Total height 146 m either way.

---

