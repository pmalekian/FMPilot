# FM Pilot: schema of pfeiferj's mapd offline map tiles (openpilot-mapd v1.12.0 offline.capnp, MIT, Copyright 2023
# Jacob Pfeifer, https://github.com/pfeiferj/openpilot-mapd). Go annotations removed; fields unchanged. Read by
# fm_osm_map.py from the tiles sunnypilot's mapd_manager already downloads (/data/media/0/osm/offline).
@0xda3a0d9284ca402f;

struct Way {
  name @0 :Text;
  ref @1 :Text;
  maxSpeed @2 :Float64;
  minLat @3 :Float64;
  minLon @4 :Float64;
  maxLat @5 :Float64;
  maxLon @6 :Float64;
  nodes @7 :List(Coordinates);
  lanes @8 :UInt8;
  advisorySpeed @9 :Float64;
  hazard @10 :Text;
  oneWay @11 :Bool;
  maxSpeedForward @12 :Float64;
  maxSpeedBackward @13 :Float64;
}

struct Coordinates {
  latitude @0 :Float64;
  longitude @1 :Float64;
}

struct Offline {
  minLat @0 :Float64;
  minLon @1 :Float64;
  maxLat @2 :Float64;
  maxLon @3 :Float64;
  ways @4 :List(Way);
  overlap @5 :Float64;
}
