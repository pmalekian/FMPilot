# Rivian CAN research scripts (Dec 2-3, 2026)

One-off scripts used to decode what the red panda logs on front-object (buses 4/6) and park-assist (5), plus HS (1).
Findings are in `FM_PILOT_HANDOFF.md` ("Rivian data on the red panda's buses"). They read `canmap.py` caches
(`python canmap.py extract <logs> [--buses 0,1,2,4,5,6]`) and logs under `~/fm-logs`; times are local CST (comma
clock - 6 h). Run from `tools/fm` with `python -I rivian_research/<script>.py ...`. Several have their routes and times
written in; edit them for other drives.

| Script | What it does |
|---|---|
| `hwa.py <rlogs>` | Stock Highway Assist episodes: 0x100 feature state, 0x110 enable/angle, 0x390 rack state/errors on both networks |
| `rackstate.py <route>...` | EPAS_EacStatus per network and 0x100 counts (intercepting or passing through) |
| `acm_bs.py` | Bit search of front-object messages against the ACM's own 0x110 request (route 00000128) |
| `curv_sep.py` | 0x2a3 lane curvature vs road curvature (openpilot lane fit) vs ego curvature, per route; scale |
| `curve844.py`, `curve_lead.py` | The 8:44 curve: curvature field vs steering, its lead time, bits that flip around a moment |
| `pulse.py <route> <HH:MM:SS.s> <dur> <tol>` | Bits that switch on near a time for about a duration (found the hands-on notice) |
| `conf.py`, `masked_bs.py` | 0x2a3 line-detected flag through marked/unmarked roads; lane-slot bit search with the flag set |
| `lc240.py`, `yaw240.py` | 0x240 through lane changes and its yaw-rate fit |
| `scale.py` | Width/scale fits for a field |
| `us12.py <route> <HH:MM:SS> <span>`, `us_map.py`, `us_at.py` | Park-assist ultrasonics (0x636-0x639): values around a time, front/rear/side split, laser calibration readings |
| `us_dec3.py` | Dec 3 laser readings (sensor codes FDS..RPS) vs the 12 fields; the full ultrasonic map |
| `objlist.py`, `records.py` | Object messages vs the Mando radar's tracks (HS 0x500-0x51f); 26-byte records in 0x225-0x22b (first pass) |
| `lanes.py [--addr 0x2a3]` | Lane-line messages vs openpilot's line coefficients (offset, heading, curvature); bit search |
| `outer.py <rlogs>` | Caches openpilot's outer lane lines and road edges per segment (`outer.npz`) for the `0x2a4` work |
| `linetype.py` | Line type (dashed/solid/double) and color fields in 0x2a3/0x2a4; road edges in 0x2a4 |
| `mapref.py <rlogs>`, `mapsearch.py [--all]` | sunnypilot's OSM map data per segment (`map.npz`); bit search of HS for map content (limit, road class, curvature ahead) |
| `dark.py` | Lane-line confidence, openpilot vs Rivian, Dec 1 night vs Dec 2-3 daytime, by speed band |
| `night_vs_day.py` | Same road (I-290) day vs night: detection, flicker, line and lane-width jitter, openpilot vs Rivian |
| `night_types.py` | Same road day vs night: line type/color flips, undecided, right-yellow misreads; car track length and jitter |
| `yellow_edge.py` | Rivian's yellow lines / road edges vs sunnypilot's Road Edge Lane Change detector replayed on the logs |
| `objheading.py` | Object heading search: candidate record fields vs bearing and vs the object's lateral velocity at lags |
| `fallback.py` | Does Rivian's camera see a lane line where openpilot's model is unsure? Coverage, plausibility, examples |
| `objrec.py` | The 14 object records paired with moving radar tracks; `decode()` gives distance, lateral, speed |
| `slots_at_video.py` | Cars on the driver screen (`~/fm-logs/video-dec3/cluster_annotations.csv`) next to decoded records, per second |
