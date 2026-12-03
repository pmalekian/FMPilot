"""Drivable OpenStreetMap roads inside a box, read straight from a Geofabrik .osm.pbf (no osmium needed).

Writes a pickle: list of dicts {id, tags, lat, lon} (node coordinates in order), roads only (highway=motorway ...
service, living_street, *_link). The box comes from the GPS in drive.npz caches (plus a margin) or --box.
Usage (from tools/fm): python -I map_research/osm_roads.py <file.osm.pbf> <out.pkl> [--box S W N E | --drives <drive.npz...>]
"""
import os
import pickle
import struct
import sys
import zlib
from multiprocessing import Pool
import numpy as np
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

ROADS = {"motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "service",
         "living_street", "road", "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link"}
F = descriptor_pb2.FieldDescriptorProto


def _schema():
  fd = descriptor_pb2.FileDescriptorProto(name="fm_osm.proto", package="fmosm", syntax="proto2")

  def msg(name, fields):
    m = fd.message_type.add(name=name)
    for num, fname, typ, label, tname in fields:
      f = m.field.add(name=fname, number=num, type=typ, label=label)
      if tname:
        f.type_name = ".fmosm." + tname
  R, O = F.LABEL_REPEATED, F.LABEL_OPTIONAL
  msg("StringTable", [(1, "s", F.TYPE_BYTES, R, None)])
  msg("DenseNodes", [(1, "id", F.TYPE_SINT64, R, None), (8, "lat", F.TYPE_SINT64, R, None),
                     (9, "lon", F.TYPE_SINT64, R, None), (10, "keys_vals", F.TYPE_INT32, R, None)])
  msg("Node", [(1, "id", F.TYPE_SINT64, O, None), (8, "lat", F.TYPE_SINT64, O, None), (9, "lon", F.TYPE_SINT64, O, None)])
  msg("Way", [(1, "id", F.TYPE_INT64, O, None), (2, "keys", F.TYPE_UINT32, R, None), (3, "vals", F.TYPE_UINT32, R, None),
              (8, "refs", F.TYPE_SINT64, R, None)])
  msg("PrimitiveGroup", [(1, "nodes", F.TYPE_MESSAGE, R, "Node"), (2, "dense", F.TYPE_MESSAGE, O, "DenseNodes"),
                         (3, "ways", F.TYPE_MESSAGE, R, "Way")])
  msg("PrimitiveBlock", [(1, "stringtable", F.TYPE_MESSAGE, O, "StringTable"),
                         (2, "primitivegroup", F.TYPE_MESSAGE, R, "PrimitiveGroup"),
                         (17, "granularity", F.TYPE_INT32, O, None), (19, "lat_offset", F.TYPE_INT64, O, None),
                         (20, "lon_offset", F.TYPE_INT64, O, None)])
  pool = descriptor_pool.DescriptorPool()
  pool.Add(fd)
  return message_factory.GetMessageClass(pool.FindMessageTypeByName("fmosm.PrimitiveBlock"))


def _varint(b, i):
  v = s = 0
  while True:
    c = b[i]
    i += 1
    v |= (c & 0x7F) << s
    s += 7
    if c < 0x80:
      return v, i


def _fields(b):
  """Top-level (field, value) pairs of a small protobuf message (BlobHeader / Blob)."""
  i, out = 0, {}
  while i < len(b):
    key, i = _varint(b, i)
    f, wt = key >> 3, key & 7
    if wt == 0:
      v, i = _varint(b, i)
    elif wt == 2:
      n, i = _varint(b, i)
      v, i = b[i:i + n], i + n
    else:
      raise ValueError(f"wire type {wt}")
    out[f] = v
  return out


def blobs(path):
  """(offset, size, type) of every blob."""
  out = []
  with open(path, "rb") as f:
    off = 0
    while True:
      h = f.read(4)
      if len(h) < 4:
        return out
      n = struct.unpack(">I", h)[0]
      hdr = _fields(f.read(n))
      size = hdr[3]
      out.append((off + 4 + n, size, hdr[1].decode()))
      f.seek(size, 1)
      off += 4 + n + size


_PB = None


def _block(path, off, size):
  global _PB
  if _PB is None:
    _PB = _schema()
  with open(path, "rb") as f:
    f.seek(off)
    blob = _fields(f.read(size))
  raw = zlib.decompress(blob[3]) if 3 in blob else blob[1]
  pb = _PB()
  pb.ParseFromString(raw)
  return pb


def work(args):
  path, off, size, box = args
  pb = _block(path, off, size)
  st = pb.stringtable.s
  gran = pb.granularity or 100
  s, w, n, e = box
  ids, lats, lons, ways = [], [], [], []
  for g in pb.primitivegroup:
    if len(g.dense.id):
      i = np.cumsum(np.array(g.dense.id, dtype=np.int64))
      la = (pb.lat_offset + gran * np.cumsum(np.array(g.dense.lat, dtype=np.int64))) * 1e-9
      lo = (pb.lon_offset + gran * np.cumsum(np.array(g.dense.lon, dtype=np.int64))) * 1e-9
      k = (la >= s) & (la <= n) & (lo >= w) & (lo <= e)
      ids.append(i[k])
      lats.append(la[k])
      lons.append(lo[k])
    for nd in g.nodes:
      la, lo = (pb.lat_offset + gran * nd.lat) * 1e-9, (pb.lon_offset + gran * nd.lon) * 1e-9
      if s <= la <= n and w <= lo <= e:
        ids.append(np.array([nd.id]))
        lats.append(np.array([la]))
        lons.append(np.array([lo]))
    for wy in g.ways:
      tags = {st[k].decode(): st[v].decode() for k, v in zip(wy.keys, wy.vals)}
      if tags.get("highway") in ROADS:
        ways.append((wy.id, tags, np.cumsum(np.array(wy.refs, dtype=np.int64))))
  cat = (lambda x, dt: np.concatenate(x) if x else np.zeros(0, dt))
  return cat(ids, np.int64), cat(lats, float), cat(lons, float), ways


def box_from_drives(paths, margin=0.02):
  g = np.concatenate([np.load(p)["gps"] for p in paths])
  g = g[(g[:, 6] > 0) & (np.abs(g[:, 1]) > 1)]
  return (g[:, 1].min() - margin, g[:, 2].min() - margin, g[:, 1].max() + margin, g[:, 2].max() + margin)


def main():
  pbf, out = sys.argv[1], sys.argv[2]
  if sys.argv[3] == "--box":
    box = tuple(float(x) for x in sys.argv[4:8])
  else:
    box = box_from_drives(sys.argv[4:])
  bl = [b for b in blobs(pbf) if b[2] == "OSMData"]
  ids, lats, lons, ways = [], [], [], []
  with Pool(os.cpu_count()) as pool:
    for i, la, lo, wy in pool.imap(work, [(pbf, o, s, box) for o, s, _ in bl], chunksize=4):
      ids.append(i)
      lats.append(la)
      lons.append(lo)
      ways += wy
  ids, lats, lons = np.concatenate(ids), np.concatenate(lats), np.concatenate(lons)
  order = np.argsort(ids)
  ids, lats, lons = ids[order], lats[order], lons[order]
  roads = []
  for wid, tags, refs in ways:
    j = np.clip(np.searchsorted(ids, refs), 0, len(ids) - 1)
    hit = ids[j] == refs
    if hit.sum() < 2:
      continue
    roads.append({"id": int(wid), "tags": tags, "lat": lats[j[hit]], "lon": lons[j[hit]], "partial": not hit.all()})
  with open(out, "wb") as f:
    pickle.dump({"box": box, "roads": roads}, f)
  print(f"box {box}: {len(bl)} blocks, {len(ids)} nodes in box, {len(roads)} roads")


if __name__ == "__main__":
  main()
