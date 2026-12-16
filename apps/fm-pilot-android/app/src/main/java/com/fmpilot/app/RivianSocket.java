package com.fmpilot.app;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.SecureRandom;
import java.util.Base64;
import java.util.UUID;

import javax.net.ssl.HttpsURLConnection;
import javax.net.ssl.SSLParameters;
import javax.net.ssl.SSLSocket;
import javax.net.ssl.SSLSocketFactory;

/**
 * Rivian's subscription web socket (graphql-transport-ws) with one ParallaxMessages subscription. A minimal RFC 6455
 * client (TLS with hostname check, masked client frames, ping/pong, fragments) so the app stays library-free.
 * run() blocks until the connection ends or close() is called.
 */
public final class RivianSocket {
  static final String HOST = "api.rivian.com";
  static final String PATH = "/gql-consumer-subscriptions/graphql";
  static final String SUB = "subscription ParallaxMessages($vehicleId: String!, $rvms: [String!]) { "
      + "parallaxMessages(vehicleId: $vehicleId, rvms: $rvms) { payload timestamp rvm } }";
  static final int PING_S = 30;  // web socket ping when quiet; no answer in 2 rounds = dead connection

  public interface Listener {
    /** a Parallax message: its topic and decoded protobuf payload (empty when the topic is empty) */
    void onMessage(String rvm, byte[] payload);

    /** subscribed and receiving */
    void onReady();
  }

  private final String userSession, vehicleId;
  private final String[] topics;
  private final Listener listener;
  private volatile SSLSocket sock;
  private volatile Socket rawSock;
  private volatile boolean closed;
  private final Object writeLock = new Object();
  private volatile OutputStream out;
  /** when anything last arrived (wall clock ms); pongs count */
  public volatile long lastRxMs;
  private final SecureRandom rnd = new SecureRandom();

  public RivianSocket(String userSession, String vehicleId, String[] topics, Listener l) {
    this.userSession = userSession;
    this.vehicleId = vehicleId;
    this.topics = topics;
    this.listener = l;
  }

  public void close() {
    closed = true;
    try {
      if (sock != null) sock.close();
      if (rawSock != null) rawSock.close();
    } catch (IOException ignored) {
      // closing anyway
    }
  }

  /** send a web socket ping now (from a keep-alive alarm); false if the connection isn't open */
  public boolean ping() {
    OutputStream o = out;
    if (o == null || closed) return false;
    try {
      sendFrame(o, 0x9, new byte[0]);
      return true;
    } catch (IOException e) {
      return false;
    }
  }

  public void run() throws Exception {
    Socket raw = new Socket();
    rawSock = raw;
    if (closed) throw new IOException("closed");
    raw.connect(new InetSocketAddress(HOST, 443), 15000);
    SSLSocket s = (SSLSocket) ((SSLSocketFactory) SSLSocketFactory.getDefault()).createSocket(raw, HOST, 443, true);  // TLS with SNI
    sock = s;
    SSLParameters sp = s.getSSLParameters();
    sp.setEndpointIdentificationAlgorithm("HTTPS");  // certificate must be for HOST
    s.setSSLParameters(sp);
    s.startHandshake();
    // Android's default verifier checks again (a desktop JDK's default verifier refuses everything, so skip it there)
    boolean android = System.getProperty("java.vendor", "").toLowerCase(java.util.Locale.ROOT).contains("android");
    if (android && !HttpsURLConnection.getDefaultHostnameVerifier().verify(HOST, s.getSession())) {
      throw new IOException("TLS certificate isn't for " + HOST);
    }
    s.setSoTimeout(PING_S * 1000);
    OutputStream out = s.getOutputStream();
    this.out = out;
    lastRxMs = System.currentTimeMillis();
    DataInputStream in = new DataInputStream(s.getInputStream());

    byte[] k = new byte[16];
    rnd.nextBytes(k);
    String key = Base64.getEncoder().encodeToString(k);
    String req = "GET " + PATH + " HTTP/1.1\r\nHost: " + HOST + "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        + "Sec-WebSocket-Key: " + key + "\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: graphql-transport-ws\r\n"
        + "User-Agent: " + RivianApi.USER_AGENT + "\r\n\r\n";
    out.write(req.getBytes(StandardCharsets.US_ASCII));
    out.flush();
    String status = line(in);
    if (!status.contains(" 101")) throw new IOException("Rivian web socket refused: " + status);
    String accept = "";
    for (String h; !(h = line(in)).isEmpty(); ) {
      if (h.toLowerCase(java.util.Locale.ROOT).startsWith("sec-websocket-accept:")) accept = h.substring(21).trim();
    }
    String want = Base64.getEncoder().encodeToString(MessageDigest.getInstance("SHA-1")
        .digest((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").getBytes(StandardCharsets.US_ASCII)));
    if (!want.equals(accept)) throw new IOException("bad web socket handshake");

    JSONObject init = new JSONObject().put("type", "connection_init").put("payload", new JSONObject()
        .put("client-name", RivianApi.CLIENT_NAME).put("client-version", "1.13.0-1494")
        .put("dc-cid", "m-ios-" + UUID.randomUUID()).put("u-sess", userSession));
    sendText(out, init.toString());

    String subId = UUID.randomUUID().toString();
    int quiet = 0;
    ByteArrayOutputStream frag = new ByteArrayOutputStream();
    int fragOp = 0;
    while (!closed) {
      int b0, b1;
      try {
        b0 = in.readUnsignedByte();
      } catch (SocketTimeoutException e) {
        if (++quiet > 2) throw new IOException("Rivian connection went silent");
        sendFrame(out, 0x9, new byte[0]);  // ping
        continue;
      }
      quiet = 0;
      lastRxMs = System.currentTimeMillis();
      b1 = in.readUnsignedByte();
      long len = b1 & 0x7f;
      if (len == 126) len = in.readUnsignedShort();
      else if (len == 127) len = in.readLong();
      if (len < 0 || len > 8_000_000) throw new IOException("frame too large");
      byte[] mask = null;
      if ((b1 & 0x80) != 0) {
        mask = new byte[4];
        in.readFully(mask);
      }
      byte[] data = new byte[(int) len];
      in.readFully(data);
      if (mask != null) for (int i = 0; i < data.length; i++) data[i] ^= mask[i & 3];
      int op = b0 & 0x0f;
      boolean fin = (b0 & 0x80) != 0;
      if (op == 0x8) throw new IOException("Rivian closed the connection" + closeReason(data));
      if (op == 0x9) {
        sendFrame(out, 0xA, data);
        continue;
      }
      if (op == 0xA) continue;
      if (op != 0) {
        fragOp = op;
        frag.reset();
      }
      frag.write(data);
      if (!fin) continue;
      if (fragOp != 0x1) continue;  // only text frames carry protocol messages
      handle(out, new JSONObject(frag.toString(StandardCharsets.UTF_8.name())), subId);
    }
  }

  private void handle(OutputStream out, JSONObject m, String subId) throws Exception {
    String type = m.optString("type");
    switch (type) {
      case "connection_ack": {
        JSONObject vars = new JSONObject().put("vehicleId", vehicleId).put("rvms", new JSONArray(topics));
        sendText(out, new JSONObject().put("id", subId).put("type", "subscribe").put("payload", new JSONObject()
            .put("operationName", "ParallaxMessages").put("query", SUB).put("variables", vars)).toString());
        listener.onReady();
        break;
      }
      case "ping":
        sendText(out, new JSONObject().put("type", "pong").toString());
        break;
      case "next": {
        JSONObject p = m.optJSONObject("payload");
        if (p != null && p.optJSONArray("errors") != null) throw error(p.getJSONArray("errors"));
        JSONObject d = p == null ? null : p.optJSONObject("data");
        JSONObject msg = d == null ? null : d.optJSONObject("parallaxMessages");
        if (msg == null) break;
        String b64 = msg.optString("payload", "");
        listener.onMessage(msg.optString("rvm", ""), b64.isEmpty() ? new byte[0] : Base64.getDecoder().decode(b64));
        break;
      }
      case "error": {
        JSONArray errs = m.optJSONArray("payload");
        throw errs == null ? new IOException("subscription error: " + m) : error(errs);
      }
      case "complete":
        throw new IOException("Rivian ended the subscription");
      default:
        break;
    }
  }

  private static IOException error(JSONArray errs) {
    String text = errs.toString();
    if (text.contains("UNAUTHENTICATED") || text.toLowerCase(java.util.Locale.ROOT).contains("unauthorized")) {
      return new RivianApi.AuthException("Rivian session expired. Log in again.");
    }
    return new IOException("subscription error: " + (text.length() > 300 ? text.substring(0, 300) : text));
  }

  private static String closeReason(byte[] d) {
    if (d.length < 2) return "";
    int code = ((d[0] & 0xff) << 8) | (d[1] & 0xff);
    String why = new String(d, 2, d.length - 2, StandardCharsets.UTF_8);
    return " (" + code + (why.isEmpty() ? "" : " " + why) + ")";
  }

  private void sendText(OutputStream out, String s) throws IOException {
    sendFrame(out, 0x1, s.getBytes(StandardCharsets.UTF_8));
  }

  private void sendFrame(OutputStream out, int op, byte[] data) throws IOException {
    synchronized (writeLock) {
      ByteArrayOutputStream f = new ByteArrayOutputStream(data.length + 14);
      f.write(0x80 | op);
      if (data.length < 126) {
        f.write(0x80 | data.length);
      } else if (data.length < 65536) {
        f.write(0x80 | 126);
        f.write(data.length >> 8);
        f.write(data.length);
      } else {
        f.write(0x80 | 127);
        for (int i = 7; i >= 0; i--) f.write((int) ((long) data.length >> (8 * i)));
      }
      byte[] mask = new byte[4];
      rnd.nextBytes(mask);
      f.write(mask);
      for (int i = 0; i < data.length; i++) f.write(data[i] ^ mask[i & 3]);
      out.write(f.toByteArray());
      out.flush();
    }
  }

  private static String line(InputStream in) throws IOException {
    ByteArrayOutputStream b = new ByteArrayOutputStream();
    for (int c; (c = in.read()) != -1; ) {
      if (c == '\n') break;
      if (c != '\r') b.write(c);
      if (b.size() > 8192) throw new IOException("header too long");
    }
    return b.toString(StandardCharsets.US_ASCII.name());
  }
}
