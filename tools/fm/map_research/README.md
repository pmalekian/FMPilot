# Map research scripts (Dec 3, 2026)

Offline checks for the map project (OpenStreetMap for intersection turns, lane landing, keeping right on unmarked
two-way roads). Findings are in `FM_PILOT_HANDOFF.md` ("Map project"). OSM comes from Geofabrik's Illinois extract
(`~/fm-maps/osm/illinois-latest.osm.pbf`); pyosmium isn't installed, so `osm_roads.py` reads the .pbf with protobuf.
Run from `tools/fm` with `python -I map_research/<script>.py ...` (repo venv).

| Script | What it does |
|---|---|
| `drive_cache.py <rlogs>` | Per segment `drive.npz`: u-blox GPS, carState, latActive, openpilot's lane lines/road edges (needs repo PYTHONPATH, not `-I`) |
| `osm_roads.py <pbf> <out.pkl> --drives <drive.npz...>` | Drivable OSM roads (all tags, node coordinates) inside the drives' box |
| `mapmatch.py` | GPS fix -> OSM road by distance and heading; direction along the way; offset from its center line |
| `coverage.py <roads.pkl>` | OSM tag coverage (one-way, lanes, lanes:forward/backward, turn:lanes, parking, width) by road class on the roads driven; truck position across unmarked two-way roads |
| `replay_landing.py <fm-roads.npz> [route ...]` | The real Turn Lane Log, Keep Right and map code (MapAssist on the comma's road file) over logged drives, open loop: per turn what it would have decided and how hard it would have pulled; Keep Right's activity. Needs the map-lanes code on PYTHONPATH and the `drive.npz` / `canmap.npz` caches |
| `bits.py` | Motorola bit fields as the research scripts number them |
| `landing.py <roads.pkl> [route ...]` | Every intersection turn: road turned onto (OSM lanes our way), landing lane from openpilot's right road edge and Rivian's near-line type/color (`0x2a3`), CST time, who steered |
