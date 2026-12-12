package com.fmpilot.app;

import java.io.IOException;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLDecoder;
import java.nio.charset.StandardCharsets;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Where a Google Maps share points: the destination's latitude and longitude, read from the link Maps shares
 * (maps.app.goo.gl short links are followed to the full maps URL). No Google API key; nothing is geocoded.
 */
public final class MapsLink {
  private MapsLink() {}

  public static final class Place {
    public final double lat, lon;
    public final String label;

    Place(double lat, double lon, String label) {
      this.lat = lat;
      this.lon = lon;
      this.label = label;
    }
  }

  private static final String NUM = "(-?\\d{1,3}\\.\\d+)";
  private static final Pattern URL_IN_TEXT = Pattern.compile("https?://\\S+");
  // a directions URL lists each stop as !1d<lon>!2d<lat>; the last one is the destination
  private static final Pattern DIR_STOP = Pattern.compile("!1d" + NUM + "!2d" + NUM);
  // a place URL pins the place as !3d<lat>!4d<lon>
  private static final Pattern PIN = Pattern.compile("!3d" + NUM + "!4d" + NUM);
  private static final Pattern QUERY = Pattern.compile(
      "[?&](?:q|query|daddr|destination|ll|center)=" + NUM + "(?:,|%2C)\\s*" + NUM, Pattern.CASE_INSENSITIVE);
  private static final Pattern AT = Pattern.compile("/@" + NUM + "," + NUM);
  private static final Pattern GEO = Pattern.compile("^geo:" + NUM + "," + NUM);
  private static final Pattern PLAIN = Pattern.compile("^\\s*" + NUM + "\\s*,\\s*" + NUM + "\\s*$");

  /** the first http(s) link in shared text, or null */
  public static String findUrl(String text) {
    if (text == null) return null;
    Matcher m = URL_IN_TEXT.matcher(text);
    return m.find() ? m.group() : null;
  }

  /** the first line of the shared text that isn't the link: Maps puts the place name there */
  public static String labelOf(String text) {
    if (text == null) return "";
    for (String line : text.split("\\r?\\n")) {
      String t = line.trim();
      if (!t.isEmpty() && !t.startsWith("http")) return t;
    }
    return "";
  }

  private static boolean valid(double lat, double lon) {
    return lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180 && !(lat == 0 && lon == 0);
  }

  /** coordinates in a full Maps URL (or geo: URI or "lat, lon" text), or null */
  public static double[] coordsIn(String s) {
    if (s == null) return null;
    String u;
    try {
      u = URLDecoder.decode(s, StandardCharsets.UTF_8.name());
    } catch (Exception e) {
      u = s;
    }
    Matcher m = DIR_STOP.matcher(u);
    double[] last = null;
    while (m.find()) {
      double lon = Double.parseDouble(m.group(1)), lat = Double.parseDouble(m.group(2));
      if (valid(lat, lon)) last = new double[]{lat, lon};
    }
    if (last != null && u.contains("/dir/")) return last;
    m = PIN.matcher(u);
    last = null;
    while (m.find()) {
      double lat = Double.parseDouble(m.group(1)), lon = Double.parseDouble(m.group(2));
      if (valid(lat, lon)) last = new double[]{lat, lon};
    }
    if (last != null) return last;
    for (Pattern p : new Pattern[]{QUERY, GEO, PLAIN, AT}) {
      m = p.matcher(u);
      if (m.find()) {
        double lat = Double.parseDouble(m.group(1)), lon = Double.parseDouble(m.group(2));
        if (valid(lat, lon)) return new double[]{lat, lon};
      }
    }
    return null;
  }

  /** follows redirects (short links) by hand, up to 6 hops; returns the final URL */
  public static String resolve(String url) throws IOException {
    String cur = url;
    for (int i = 0; i < 6; i++) {
      HttpURLConnection c = (HttpURLConnection) new URL(cur).openConnection();
      c.setInstanceFollowRedirects(false);
      c.setConnectTimeout(10000);
      c.setReadTimeout(10000);
      c.setRequestProperty("User-Agent", "Mozilla/5.0 (Linux; Android 15) FM Pilot");
      int code = c.getResponseCode();
      String loc = c.getHeaderField("Location");
      c.disconnect();
      if (code >= 300 && code < 400 && loc != null) {
        cur = new URL(new URL(cur), loc).toString();
        if (coordsIn(cur) != null) return cur;
      } else {
        return cur;
      }
    }
    return cur;
  }

  /** shared text from Google Maps (or a geo: URI / "lat, lon") -> the destination */
  public static Place fromShare(String text) throws IOException {
    String label = labelOf(text);
    double[] c = coordsIn(text);
    if (c == null) {
      String url = findUrl(text);
      if (url != null) c = coordsIn(resolve(url));
    }
    if (c == null) throw new IOException("couldn't find the destination's location in that link. "
        + "Share the place itself (tap it, then Share) or a route to it.");
    return new Place(c[0], c[1], label);
  }
}
