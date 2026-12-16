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
 * Charging stops the truck adds are at 3.3.2 and are skipped: the comma gets the next named stop, and Rivian's route
 * (3.10) up to it, which the comma's navd follows (route_vias.py on fm-sync/evp-rivian-route).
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

  /** Rivian's planned route (3.10, Google encoded polyline) cut at the first stop, re-encoded; "" when there's none. */
  public static String routeToFirstStop(byte[] trip, Stop first) {
    if (trip == null || trip.length == 0 || first == null) return "";
    for (byte[] route : bytes(parse(trip), 3)) {
      for (byte[] poly : bytes(parse(route), 10)) {
        List<double[]> pts = decodePolyline(new String(poly, StandardCharsets.UTF_8));
        if (pts.size() < 2) continue;
        int end = nearestFirstApproach(pts, first.lat, first.lon);
        return encodePolyline(pts.subList(0, end + 1));
      }
    }
    return "";
  }

  /** the first time the route comes within 80 m of the point (closest spot of that pass), else its closest point */
  static int nearestFirstApproach(List<double[]> pts, double lat, double lon) {
    int best = 0;
    double bestD = Double.MAX_VALUE;
    boolean close = false;
    for (int i = 0; i < pts.size(); i++) {
      double d = meters(pts.get(i)[0], pts.get(i)[1], lat, lon);
      if (d < bestD) {
        bestD = d;
        best = i;
      }
      if (d < 80) close = true;
      else if (close) break;  // left the stop's surroundings after the first pass
    }
    return best;
  }

  /** true when the new route leaves the old one by more than tolM anywhere (a different way, not just progress) */
  public static boolean routeChanged(String oldPoly, String newPoly, double tolM) {
    if (oldPoly == null || oldPoly.isEmpty()) return newPoly != null && !newPoly.isEmpty();
    if (newPoly == null || newPoly.isEmpty()) return true;
    List<double[]> a = decodePolyline(oldPoly), b = decodePolyline(newPoly);
    if (a.size() < 2) return true;
    for (int i = 0; i < b.size(); i += Math.max(1, b.size() / 200)) {
      double[] p = b.get(i);
      double best = Double.MAX_VALUE;
      for (int j = 0; j + 1 < a.size() && best > tolM; j++) best = Math.min(best, segmentMeters(p, a.get(j), a.get(j + 1)));
      if (best > tolM) return true;
    }
    return false;
  }

  public static double meters(double lat1, double lon1, double lat2, double lon2) {
    double k = 111195.0, x = (lon2 - lon1) * k * Math.cos(Math.toRadians((lat1 + lat2) / 2)), y = (lat2 - lat1) * k;
    return Math.hypot(x, y);
  }

  private static double segmentMeters(double[] p, double[] a, double[] b) {
    double k = 111195.0, c = Math.cos(Math.toRadians(p[0]));
    double ax = (a[1] - p[1]) * k * c, ay = (a[0] - p[0]) * k, bx = (b[1] - p[1]) * k * c, by = (b[0] - p[0]) * k;
    double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, -(ax * dx + ay * dy) / l2));
    return Math.hypot(ax + t * dx, ay + t * dy);
  }

  /** Google encoded polyline (precision 5) -> [lat, lon] points */
  public static List<double[]> decodePolyline(String s) {
    List<double[]> out = new ArrayList<>();
    int i = 0;
    long lat = 0, lon = 0;
    while (i < s.length()) {
      long[] v = new long[2];
      for (int k = 0; k < 2; k++) {
        long result = 0;
        int shift = 0, b;
        do {
          if (i >= s.length()) return out;
          b = s.charAt(i++) - 63;
          result |= (long) (b & 0x1f) << shift;
          shift += 5;
        } while (b >= 0x20);
        v[k] = (result & 1) != 0 ? ~(result >> 1) : result >> 1;
      }
      lat += v[0];
      lon += v[1];
      out.add(new double[] {lat / 1e5, lon / 1e5});
    }
    return out;
  }

  public static String encodePolyline(List<double[]> pts) {
    StringBuilder sb = new StringBuilder();
    long pLat = 0, pLon = 0;
    for (double[] p : pts) {
      long lat = Math.round(p[0] * 1e5), lon = Math.round(p[1] * 1e5);
      for (long v : new long[] {lat - pLat, lon - pLon}) {
        v = v < 0 ? ~(v << 1) : v << 1;
        while (v >= 0x20) {
          sb.append((char) ((0x20 | (v & 0x1f)) + 63));
          v >>= 5;
        }
        sb.append((char) (v + 63));
      }
      pLat = lat;
      pLon = lon;
    }
    return sb.toString();
  }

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
