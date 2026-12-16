package com.fmpilot.app;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * Rivian's (unofficial) GraphQL gateway: sign in with email + password + one-time code, list the account's vehicles.
 * Queries and headers follow rivian-python-client (bretterer/rivian-python-client, Apache-2.0). Plain Java + org.json
 * so it also runs on a desktop JDK (tools/RivianCheck.java). The password is never stored; only the session tokens.
 */
public final class RivianApi {
  static final String GATEWAY = "https://rivian.com/api/gql/gateway/graphql";
  static final String CLIENT_NAME = "com.rivian.ios.consumer-apollo-ios";
  static final String USER_AGENT = "RivianApp/707 CFNetwork/1237 Darwin/20.4.0";

  static final String MFA_FIELDS = "{ __typename ... on MfaEmailChannel { mfaId default email } "
      + "... on MfaPhoneChannel { mfaId default phone } "
      + "... on MfaAuthenticatorChannel { mfaId nickname authenticatorType default } }";
  static final String LOGIN = "mutation Login($email: String!, $password: String!) { login(email: $email, password: $password) "
      + "{ __typename ... on MobileLoginResponse { userSessionToken } ... on MobileMFALoginResponse { otpToken "
      + "targetChannel " + MFA_FIELDS + " channels " + MFA_FIELDS + " } } }";
  static final String[] OTP_FIELDS = {"loginWithOTP", "loginWithOTPV2"};  // tried in order, as rivian-python-client
  static final String OTP_LOGIN = "mutation LoginWithOTP($email: String!, $otpCode: String!, $otpToken: String!) { "
      + "%s(email: $email, otpCode: $otpCode, otpToken: $otpToken) { __typename ... on MobileLoginResponse { userSessionToken } } }";
  static final String CSRF = "mutation CreateCSRFToken { createCsrfToken { __typename csrfToken appSessionToken } }";
  static final String USER = "query getUserInfo { currentUser { __typename id vehicles { id name vehicle { id model modelYear } } } }";

  /** The tokens a signed-in session needs. csrf and app may be empty (newer Rivian apps don't use them). */
  public static final class Session {
    public String csrf = "", app = "", user = "";
    /** set while a login waits for its one-time code */
    public String otpToken = "", email = "";

    public boolean signedIn() {
      return !user.isEmpty();
    }
  }

  public static final class Vehicle {
    public final String id, name, model;

    Vehicle(String id, String name, String model) {
      this.id = id;
      this.name = name;
      this.model = model;
    }

    @Override
    public String toString() {
      return (name.isEmpty() ? model : name + " (" + model + ")");
    }
  }

  private RivianApi() {}

  /** Step 1. Returns true when signed in, false when Rivian sent a one-time code (then call verifyCode). */
  public static boolean login(Session s, String email, String password) throws Exception {
    s.csrf = s.app = s.user = s.otpToken = "";
    try {
      JSONObject c = query(s, false, false, "CreateCSRFToken", CSRF, null).optJSONObject("createCsrfToken");
      if (c != null) {
        s.csrf = c.optString("csrfToken", "");
        s.app = c.optString("appSessionToken", "");
      }
    } catch (IOException e) {
      // Rivian may have retired the operation; newer apps sign in without it
    }
    JSONObject v = new JSONObject().put("email", email).put("password", password);
    JSONObject login = query(s, true, false, "Login", LOGIN, v).optJSONObject("login");
    if (login == null) throw new IOException("Rivian didn't answer the login");
    if (login.has("otpToken")) {
      s.otpToken = login.getString("otpToken");
      s.email = email;
      return false;
    }
    s.user = need(login.optString("userSessionToken", ""));
    return true;
  }

  /** Step 2 for accounts with two-factor sign-in. */
  public static void verifyCode(Session s, String code) throws Exception {
    if (s.otpToken.isEmpty()) throw new IOException("No sign-in is waiting for a code. Log in again.");
    JSONObject v = new JSONObject().put("email", s.email).put("otpCode", code.trim()).put("otpToken", s.otpToken);
    IOException last = null;
    for (String field : OTP_FIELDS) {
      try {
        JSONObject r = query(s, true, false, "LoginWithOTP", String.format(OTP_LOGIN, field), v).optJSONObject(field);
        s.user = need(r == null ? "" : r.optString("userSessionToken", ""));
        s.otpToken = "";
        return;
      } catch (SchemaException e) {
        last = e;  // the server doesn't know this field; the code wasn't used, so try the next
      }
    }
    throw last;
  }

  public static List<Vehicle> vehicles(Session s) throws Exception {
    JSONObject u = query(s, false, true, "getUserInfo", USER, null).optJSONObject("currentUser");
    if (u == null) throw new AuthException("Rivian session expired. Log in again.");
    List<Vehicle> out = new ArrayList<>();
    JSONArray vs = u.optJSONArray("vehicles");
    for (int i = 0; vs != null && i < vs.length(); i++) {
      JSONObject v = vs.getJSONObject(i);
      JSONObject car = v.optJSONObject("vehicle");
      out.add(new Vehicle(v.getString("id"), v.optString("name", ""), car == null ? "" : car.optString("model", "")));
    }
    return out;
  }

  public static class SchemaException extends IOException {
    SchemaException(String m) {
      super(m);
    }
  }

  public static class AuthException extends IOException {
    AuthException(String m) {
      super(m);
    }
  }

  private static String need(String token) throws IOException {
    if (token.isEmpty()) throw new IOException("Rivian's sign-in didn't return a session");
    return token;
  }

  static JSONObject query(Session s, boolean csrf, boolean user, String op, String q, JSONObject vars) throws Exception {
    JSONObject body = new JSONObject().put("operationName", op).put("query", q).put("variables", vars == null ? JSONObject.NULL : vars);
    HttpURLConnection c = (HttpURLConnection) new URL(GATEWAY).openConnection();
    c.setRequestMethod("POST");
    c.setConnectTimeout(15000);
    c.setReadTimeout(30000);
    c.setDoOutput(true);
    c.setRequestProperty("User-Agent", USER_AGENT);
    c.setRequestProperty("Accept", "application/json");
    c.setRequestProperty("Content-Type", "application/json");
    c.setRequestProperty("Apollographql-Client-Name", CLIENT_NAME);
    if (csrf && !s.csrf.isEmpty()) c.setRequestProperty("Csrf-Token", s.csrf);
    if (!s.app.isEmpty()) c.setRequestProperty("A-Sess", s.app);
    if (user && !s.user.isEmpty()) c.setRequestProperty("U-Sess", s.user);
    try (OutputStream o = c.getOutputStream()) {
      o.write(body.toString().getBytes(StandardCharsets.UTF_8));
    }
    int code = c.getResponseCode();
    InputStream in = code >= 400 ? c.getErrorStream() : c.getInputStream();
    String text = in == null ? "" : read(in);
    c.disconnect();
    JSONObject r;
    try {
      r = new JSONObject(text);
    } catch (Exception e) {
      throw new IOException("Rivian HTTP " + code);
    }
    JSONArray errs = r.optJSONArray("errors");
    if (errs != null && errs.length() > 0) {
      JSONObject e = errs.getJSONObject(0);
      JSONObject ext = e.optJSONObject("extensions");
      String kind = ext == null ? "" : ext.optString("code", "");
      String msg = e.optString("message", kind);
      if (kind.equals("GRAPHQL_VALIDATION_FAILED") || msg.contains("Cannot query field")) throw new SchemaException(msg);
      if (kind.equals("UNAUTHENTICATED") || code == 401) throw new AuthException("Rivian session expired. Log in again.");
      if (kind.equals("BAD_CURRENT_PASSWORD") || kind.equals("BAD_USER_INPUT") || msg.toLowerCase(java.util.Locale.ROOT).contains("password")) {
        throw new IOException("Rivian refused the sign-in (" + msg + ")");
      }
      throw new IOException("Rivian: " + msg);
    }
    if (code >= 400) throw new IOException("Rivian HTTP " + code);
    JSONObject data = r.optJSONObject("data");
    return data == null ? new JSONObject() : data;
  }

  static String read(InputStream in) throws IOException {
    ByteArrayOutputStream b = new ByteArrayOutputStream();
    byte[] buf = new byte[8192];
    int n;
    while ((n = in.read(buf)) > 0) b.write(buf, 0, n);
    return b.toString(StandardCharsets.UTF_8.name());
  }
}
