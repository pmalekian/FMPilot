package com.fmpilot.app;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Decodes the truck's navigation.navigation_service.trip_info (protobuf; empty = not navigating). Layout from
 * walthowd/rivian-gen2-key-poc (trip.py) and checked on a 2022 R1S (Dec 15, 2026):
 * 3 = route { 1: metres, 2: seconds, 3: stop { 1: { 1: {1 lat, 2 lng}, 2: entrance {1 lat, 2 lng}, 4: name,
 * 5: place id, 7: arrival battery %, 9: {1: ETA epoch s} } }, 4: sections, 10: whole-route polyline }.
 * Charging stops the truck adds are at 3.3.2 and are skipped: the comma gets the next named stop.
 */
public final class RivianTrip {
  public static final class Stop {
    public final String name, placeId;
    public final double lat, lon;  // the entrance when the truck gives one, else the place's pin
    public final long etaEpochS;

    Stop(String name, String placeId, double lat, double lon, long eta) {
      this.name = name;
      this.placeId = placeId;
      this.lat = lat;
      this.lon = lon;
      this.etaEpochS = eta;
    }

    /** same destination as o (same place, or within ~50 m) */
    public boolean same(Stop o) {
      if (o == null) return false;
      if (!placeId.isEmpty() && placeId.equals(o.placeId)) return true;
      return Math.abs(lat - o.lat) < 0.0005 && Math.abs(lon - o.lon) < 0.0005;
    }
  }

  private RivianTrip() {}

  /** the named stops in order; empty list = not navigating */
  public static List<Stop> stops(byte[] trip) {
    List<Stop> out = new ArrayList<>();
    if (trip == null || trip.length == 0) return out;
    for (byte[] route : bytes(parse(trip), 3)) {
      for (byte[] wrap : bytes(parse(route), 3)) {
        for (byte[] dest : bytes(parse(wrap), 1)) {
          Map<Integer, List<Object>> d = parse(dest);
          List<byte[]> names = bytes(d, 4);
          if (names.isEmpty()) continue;
          double[] at = point(d, 2);
          if (at == null) at = point(d, 1);
          if (at == null) continue;
          List<byte[]> pid = bytes(d, 5);
          long eta = 0;
          for (byte[] e : bytes(d, 9)) eta = varint(parse(e), 1);
          Stop s = new Stop(str(names.get(0)), pid.isEmpty() ? "" : str(pid.get(0)), at[0], at[1], eta);
          if (out.isEmpty() || !out.get(out.size() - 1).name.equals(s.name)) out.add(s);
        }
      }
    }
    return out;
  }

  // ---- tiny protobuf reader: field -> values (Long for varint, byte[] for length/fixed) ----
  static Map<Integer, List<Object>> parse(byte[] b) {
    Map<Integer, List<Object>> out = new LinkedHashMap<>();
    int[] i = {0};
    while (i[0] < b.length) {
      long tag = readVarint(b, i);
      int f = (int) (tag >>> 3), w = (int) (tag & 7);
      if (f <= 0) throw new IllegalArgumentException("bad field");
      Object v;
      if (w == 0) {
        v = readVarint(b, i);
      } else if (w == 1 || w == 5) {
        v = slice(b, i, w == 1 ? 8 : 4);
      } else if (w == 2) {
        v = slice(b, i, (int) readVarint(b, i));
      } else {
        throw new IllegalArgumentException("wire type " + w);
      }
      out.computeIfAbsent(f, k -> new ArrayList<>()).add(new Object[] {w, v});
    }
    return out;
  }

  private static long readVarint(byte[] b, int[] i) {
    long v = 0;
    for (int s = 0; s < 64; s += 7) {
      if (i[0] >= b.length) throw new IllegalArgumentException("truncated");
      int x = b[i[0]++] & 0xff;
      v |= (long) (x & 0x7f) << s;
      if ((x & 0x80) == 0) return v;
    }
    throw new IllegalArgumentException("varint overflow");
  }

  private static byte[] slice(byte[] b, int[] i, int n) {
    if (n < 0 || i[0] + n > b.length) throw new IllegalArgumentException("truncated");
    byte[] o = new byte[n];
    System.arraycopy(b, i[0], o, 0, n);
    i[0] += n;
    return o;
  }

  private static List<byte[]> bytes(Map<Integer, List<Object>> m, int f) {
    List<byte[]> o = new ArrayList<>();
    for (Object x : m.getOrDefault(f, new ArrayList<>())) {
      Object[] wv = (Object[]) x;
      if ((int) wv[0] == 2) o.add((byte[]) wv[1]);
    }
    return o;
  }

  private static long varint(Map<Integer, List<Object>> m, int f) {
    for (Object x : m.getOrDefault(f, new ArrayList<>())) {
      Object[] wv = (Object[]) x;
      if ((int) wv[0] == 0) return (Long) wv[1];
    }
    return 0;
  }

  private static Double dbl(Map<Integer, List<Object>> m, int f) {
    for (Object x : m.getOrDefault(f, new ArrayList<>())) {
      Object[] wv = (Object[]) x;
      if ((int) wv[0] == 1) return ByteBuffer.wrap((byte[]) wv[1]).order(ByteOrder.LITTLE_ENDIAN).getDouble();
    }
    return null;
  }

  private static double[] point(Map<Integer, List<Object>> d, int f) {
    for (byte[] p : bytes(d, f)) {
      Map<Integer, List<Object>> c = parse(p);
      Double lat = dbl(c, 1), lon = dbl(c, 2);
      if (lat != null && lon != null && Math.abs(lat) <= 90 && Math.abs(lon) <= 180 && (lat != 0 || lon != 0)) {
        return new double[] {lat, lon};
      }
    }
    return null;
  }

  private static String str(byte[] b) {
    return new String(b, StandardCharsets.UTF_8);
  }
}
