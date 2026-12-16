package com.fmpilot.app;

import android.content.Context;
import android.content.SharedPreferences;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/**
 * The comma, through comma connect's athena relay (the same path the connect app uses): setNavDestination writes the
 * destination the comma's navd routes to. Works wherever the comma is online (home Wi-Fi or LTE).
 */
public final class Comma {
  static final String ATHENA = "https://athena.comma.ai/";
  static final String PREFS = "fmpilot";
  static final int QUEUE_S = 15 * 60;  // when the comma is offline, athena holds the request this long

  private Comma() {}

  public static SharedPreferences prefs(Context c) {
    return c.getSharedPreferences(PREFS, Context.MODE_PRIVATE);  // app-private storage only
  }

  public static String dongle(Context c) {
    return prefs(c).getString("dongle", "").trim();
  }

  public static String token(Context c) {
    return prefs(c).getString("token", "").trim();
  }

  public static final class Result {
    public final boolean ok, queued;
    public final String message;

    Result(boolean ok, boolean queued, String message) {
      this.ok = ok;
      this.queued = queued;
      this.message = message;
    }
  }

  static JSONObject rpc(String dongle, String token, String method, JSONObject params, Integer expiry) throws Exception {
    JSONObject body = new JSONObject();
    body.put("method", method);
    body.put("params", params == null ? new JSONObject() : params);
    body.put("jsonrpc", "2.0");
    body.put("id", 0);
    if (expiry != null) body.put("expiry", expiry);
    HttpURLConnection c = (HttpURLConnection) new URL(ATHENA + dongle).openConnection();
    c.setRequestMethod("POST");
    c.setConnectTimeout(15000);
    c.setReadTimeout(35000);
    c.setDoOutput(true);
    c.setRequestProperty("Content-Type", "application/json");
    c.setRequestProperty("Authorization", "JWT " + token);
    try (OutputStream o = c.getOutputStream()) {
      o.write(body.toString().getBytes(StandardCharsets.UTF_8));
    }
    int code = c.getResponseCode();
    InputStream in = code >= 400 ? c.getErrorStream() : c.getInputStream();
    String text = in == null ? "" : read(in);
    c.disconnect();
    if (code == 401 || code == 403) throw new IOException("comma connect refused the token (expired?). Paste a new one in FM Pilot.");
    JSONObject out;
    try {
      out = new JSONObject(text);
    } catch (Exception e) {
      out = new JSONObject();
      out.put("error", text.isEmpty() ? ("HTTP " + code) : text);
    }
    out.put("_http", code);
    return out;
  }

  static boolean offline(JSONObject r) {
    int code = r.optInt("_http", 200);
    String err = r.optString("error", "");
    return code == 404 || code >= 500 || err.matches("(?is).*(not connected|timed? ?out|offline).*");
  }

  /** send the destination; if the comma is offline, queue it with athena for QUEUE_S */
  public static Result setDestination(Context ctx, double lat, double lon) {
    return setDestination(ctx, lat, lon, null);
  }

  /**
   * with Rivian's planned route (encoded polyline) for the comma's navd to follow; a comma build without route support
   * refuses the extra param, and then gets the destination alone
   */
  public static Result setDestination(Context ctx, double lat, double lon, String route) {
    if (route != null && !route.isEmpty()) {
      Result r = send(ctx, lat, lon, route);
      if (r.ok || !r.message.matches("(?is).*(invalid param|unexpected keyword|route|TypeError).*")) return r;
      Result plain = send(ctx, lat, lon, null);
      return plain.ok ? new Result(true, plain.queued, plain.message + " (this comma build can't take Rivian's route)") : plain;
    }
    return send(ctx, lat, lon, null);
  }

  private static Result send(Context ctx, double lat, double lon, String route) {
    String dongle = dongle(ctx), token = token(ctx);
    if (dongle.isEmpty() || token.isEmpty()) return new Result(false, false, "Open FM Pilot and enter your comma's dongle ID and token first.");
    try {
      JSONObject p = new JSONObject();
      p.put("latitude", lat);
      p.put("longitude", lon);
      if (route != null) p.put("route", route);
      JSONObject r = rpc(dongle, token, "setNavDestination", p, null);
      if (r.has("result") && !r.isNull("result")) return new Result(true, false, "Sent to the comma.");
      if (offline(r)) {
        int expiry = (int) (System.currentTimeMillis() / 1000L) + QUEUE_S;
        JSONObject q = rpc(dongle, token, "setNavDestination", p, expiry);
        if (!q.has("error") || q.isNull("error")) {
          return new Result(true, true, "The comma is offline: queued for 15 minutes. Start the truck and it will get it once it's online.");
        }
        return new Result(false, false, "The comma is offline and comma connect wouldn't queue it: " + q.optString("error"));
      }
      return new Result(false, false, "comma connect said: " + r.optString("error", r.toString()));
    } catch (Exception e) {
      return new Result(false, false, e.getMessage() == null ? e.toString() : e.getMessage());
    }
  }

  public static Result clearDestination(Context ctx) {
    try {
      JSONObject r = rpc(dongle(ctx), token(ctx), "clearNavDestination", null, null);
      if (r.has("result") && !r.isNull("result")) return new Result(true, false, "Destination cleared on the comma.");
      return new Result(false, false, offline(r) ? "The comma is offline." : r.optString("error"));
    } catch (Exception e) {
      return new Result(false, false, String.valueOf(e.getMessage()));
    }
  }

  /** hand the Rivian sign-in session to the comma (fm_rivian_navd follows the truck's navigation itself) */
  public static Result sendRivianSession(Context ctx, String userSession, String vehicleId) {
    try {
      JSONObject p = new JSONObject().put("userSession", userSession).put("vehicleId", vehicleId);
      JSONObject r = rpc(dongle(ctx), token(ctx), "fmSetRivianSession", p, null);
      if (r.has("result") && !r.isNull("result")) {
        return new Result(true, false, "Sent to the comma. Turn on Sunnylink > Developer > Follow Rivian Navigation.");
      }
      if (offline(r)) return new Result(false, false, "The comma is offline. Try again with the truck on.");
      String e = r.optString("error", r.toString());
      if (e.toLowerCase(java.util.Locale.ROOT).contains("method not found")) {
        return new Result(false, false, "The comma's build doesn't have Follow Rivian Navigation yet (fm-sync/evp-rivian-route-tt).");
      }
      return new Result(false, false, "comma connect said: " + e);
    } catch (Exception e) {
      return new Result(false, false, String.valueOf(e.getMessage()));
    }
  }

  public static Result clearRivianSession(Context ctx) {
    try {
      JSONObject r = rpc(dongle(ctx), token(ctx), "fmClearRivianSession", null, null);
      if (r.has("result") && !r.isNull("result")) return new Result(true, false, "Rivian sign-in removed from the comma.");
      return new Result(false, false, offline(r) ? "The comma is offline." : r.optString("error"));
    } catch (Exception e) {
      return new Result(false, false, String.valueOf(e.getMessage()));
    }
  }

  /** the comma's Follow Rivian Navigation state: {enabled, navigation, signedIn, status}, or null */
  public static JSONObject rivianStatus(Context ctx) {
    try {
      JSONObject r = rpc(dongle(ctx), token(ctx), "fmRivianNavStatus", null, null);
      return r.optJSONObject("result");
    } catch (Exception e) {
      return null;
    }
  }

  public static Result ping(Context ctx) {
    try {
      JSONObject r = rpc(dongle(ctx), token(ctx), "getVersion", null, null);
      if (r.has("result") && !r.isNull("result")) {
        JSONObject v = r.optJSONObject("result");
        return new Result(true, false, "Connected. Branch: " + (v == null ? "?" : v.optString("branch", "?")));
      }
      return new Result(false, false, offline(r) ? "Token OK, but the comma is offline right now." : r.optString("error"));
    } catch (Exception e) {
      return new Result(false, false, String.valueOf(e.getMessage()));
    }
  }

  private static String read(InputStream in) throws IOException {
    ByteArrayOutputStream b = new ByteArrayOutputStream();
    byte[] buf = new byte[4096];
    int n;
    while ((n = in.read(buf)) > 0) b.write(buf, 0, n);
    return b.toString(StandardCharsets.UTF_8.name());
  }
}
