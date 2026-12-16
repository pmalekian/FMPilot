package com.fmpilot.app;

import android.app.AlarmManager;
import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.ServiceInfo;
import android.net.ConnectivityManager;
import android.net.Network;
import android.os.Build;
import android.os.IBinder;
import android.os.PowerManager;
import android.os.SystemClock;

import java.util.List;
import java.util.Locale;

/**
 * Follows the truck's Rivian navigation (Rivian cloud, Parallax topic trip_info) and sends the next stop to the comma
 * with the same athena setNavDestination a Google Maps share uses. Runs as a foreground service while "Follow Rivian
 * navigation" is on; restarts at boot. When Rivian navigation ends it clears the comma's destination, but only if the
 * destination there came from Rivian (a later Google Maps share is left alone).
 */
public class RivianService extends Service {
  static final String TRIP_INFO = "navigation.navigation_service.trip_info";
  static final String ACTION_KEEPALIVE = "com.fmpilot.app.RIVIAN_KEEPALIVE";
  static final String CHANNEL = "rivian";
  static final int NOTE_ID = 7;
  static final long KEEPALIVE_MS = 5 * 60_000L;  // ping from an alarm so a dozing phone keeps the connection
  static final long RESEND_MS = 10 * 60_000L;    // re-send an unchanged stop after this (the comma clears it offroad)

  private volatile boolean running, authExpired;
  private String lastRoute = "";  // Rivian's route as last sent to the comma
  private volatile RivianSocket socket;
  private Thread loop;
  private ConnectivityManager.NetworkCallback netCb;

  // ---- on/off from the app ----
  public static void start(Context c) {
    Comma.prefs(c).edit().putBoolean("rv_follow", true).apply();
    c.startForegroundService(new Intent(c, RivianService.class));
  }

  public static void stop(Context c) {
    Comma.prefs(c).edit().putBoolean("rv_follow", false).apply();
    c.stopService(new Intent(c, RivianService.class));
  }

  public static boolean following(Context c) {
    return Comma.prefs(c).getBoolean("rv_follow", false);
  }

  public static String status(Context c) {
    return Comma.prefs(c).getString("rv_status", "");
  }

  /** a Google Maps share replaced the comma's destination: Rivian's end of navigation mustn't clear it */
  public static void forgetSent(Context c) {
    Comma.prefs(c).edit().remove("rv_last").remove("rv_last_ms").apply();
  }

  @Override
  public IBinder onBind(Intent i) {
    return null;
  }

  @Override
  public int onStartCommand(Intent intent, int flags, int startId) {
    Notification n = note("Following Rivian navigation");
    if (Build.VERSION.SDK_INT >= 34) startForeground(NOTE_ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE);
    else startForeground(NOTE_ID, n);
    SharedPreferences p = Comma.prefs(this);
    if (!p.getBoolean("rv_follow", false) || p.getString("rv_user", "").isEmpty() || p.getString("rv_vehicle", "").isEmpty()) {
      stopSelf();
      return START_NOT_STICKY;
    }
    running_ = this;
    CrashLog.install(this);
    if (loop == null) {  // first start, or Android restarted the service
      running = true;
      loop = new Thread(this::run, "rivian");
      loop.start();
      watchNetwork();
    }
    scheduleKeepalive();
    return START_STICKY;
  }

  @Override
  public void onDestroy() {
    running = false;
    if (running_ == this) running_ = null;
    RivianSocket s = socket;
    if (s != null) s.close();
    if (loop != null) loop.interrupt();
    if (netCb != null) getSystemService(ConnectivityManager.class).unregisterNetworkCallback(netCb);
    getSystemService(AlarmManager.class).cancel(keepaliveIntent());
    if (!authExpired) setStatus(following(this) ? "Stopped by Android; it restarts on its own." : "Off");
    super.onDestroy();
  }

  private void run() {
    long backoff = 5_000;
    SharedPreferences p = Comma.prefs(this);
    while (running) {
      final long[] ok = {0};
      RivianSocket s = new RivianSocket(p.getString("rv_user", ""), p.getString("rv_vehicle", ""), new String[] {TRIP_INFO},
          new RivianSocket.Listener() {
            @Override
            public void onReady() {
              ok[0] = 1;
              setStatus("Connected. Waiting for navigation on the truck.");
            }

            @Override
            public void onMessage(String rvm, byte[] payload) {
              if (TRIP_INFO.equals(rvm)) onTrip(payload);
            }
          });
      socket = s;
      try {
        s.run();
      } catch (RivianApi.AuthException e) {
        setStatus("Rivian sign-in expired. Open FM Pilot and log in to Rivian again.");
        update("Rivian sign-in expired: open FM Pilot");
        running = false;
        authExpired = true;
        p.edit().putBoolean("rv_follow", false).apply();
        stopSelf();
        return;
      } catch (Exception e) {
        if (!running) return;
        if (ok[0] == 1) backoff = 5_000;
        setStatus("Reconnecting in " + backoff / 1000 + " s (" + e.getMessage() + ")");
        try {
          Thread.sleep(backoff);
        } catch (InterruptedException ie) {
          // network came back or the service is stopping
        }
        backoff = Math.min(backoff * 2, 300_000);
      }
    }
  }

  private void onTrip(byte[] payload) {
    SharedPreferences p = Comma.prefs(this);
    List<RivianTrip.Stop> stops;
    try {
      stops = RivianTrip.stops(payload);
    } catch (RuntimeException e) {
      setStatus("Couldn't read the truck's route (" + e.getMessage() + ")");
      return;
    }
    String last = p.getString("rv_last", "");
    if (stops.isEmpty()) {
      if (payload.length > 0) {
        setStatus("Navigating, but no named stop to send.");
        return;
      }
      if (!last.isEmpty() && p.getBoolean("rv_clear_on_end", true)) {
        Comma.Result r = Comma.clearDestination(this);
        if (r.ok) forgetSent(this);
        lastRoute = "";
        setStatus("Rivian navigation ended. " + r.message);
        update("Rivian navigation ended");
      } else {
        setStatus("Connected. No navigation on the truck.");
      }
      return;
    }
    RivianTrip.Stop next = stops.get(0);
    RivianTrip.Stop prev = decode(last);
    long age = System.currentTimeMillis() - p.getLong("rv_last_ms", 0);
    String route = "";
    if (p.getBoolean("rv_send_route", true)) {
      try {
        route = RivianTrip.routeToFirstStop(payload, next);
      } catch (RuntimeException e) {
        route = "";  // destination alone
      }
    }
    // a new stop, a different way there (Rivian rerouted: over 150 m off the last route sent), or a periodic re-send
    boolean rerouted = !route.isEmpty() && RivianTrip.routeChanged(lastRoute, route, 150);
    if (next.same(prev) && !rerouted && age < RESEND_MS) return;
    Comma.Result r = Comma.setDestination(this, next.lat, next.lon, route.isEmpty() ? null : route);
    if (r.ok) lastRoute = route;
    String what = next.name + (stops.size() > 1 ? " (stop 1 of " + stops.size() + ")" : "");
    if (r.ok) {
      p.edit().putString("rv_last", encode(next)).putLong("rv_last_ms", System.currentTimeMillis())
          .putString("last", "Rivian: " + next.name).apply();
      setStatus((r.queued ? "Queued for the comma: " : "Sent to the comma: ") + what
          + (route.isEmpty() ? "" : (rerouted && next.same(prev) ? " (Rivian's new route)" : " (with Rivian's route)")));
      update((r.queued ? "Queued: " : "Sent: ") + next.name);
    } else {
      setStatus("Couldn't send " + what + ": " + r.message);
      update("Not sent: " + next.name);
    }
  }

  private static String encode(RivianTrip.Stop s) {
    return String.format(Locale.US, "%f|%f|%s", s.lat, s.lon, s.placeId);
  }

  private static RivianTrip.Stop decode(String s) {
    String[] f = s.split("\\|", 3);
    if (f.length < 3) return null;
    try {
      return new RivianTrip.Stop("", f[2], Double.parseDouble(f[0]), Double.parseDouble(f[1]), 0);
    } catch (NumberFormatException e) {
      return null;
    }
  }

  // ---- keeping the connection alive on a dozing phone ----
  private PendingIntent keepaliveIntent() {
    // a broadcast, not a service start: Android may refuse a foreground-service start from an inexact alarm
    Intent i = new Intent(this, KeepaliveReceiver.class).setAction(ACTION_KEEPALIVE);
    return PendingIntent.getBroadcast(this, 1, i, PendingIntent.FLAG_UPDATE_CURRENT | PendingIntent.FLAG_IMMUTABLE);
  }

  private static volatile RivianService running_;

  /** from the keep-alive alarm (KeepaliveReceiver) */
  static void onKeepalive() {
    RivianService s = running_;
    if (s == null) return;
    s.keepalive();
    s.scheduleKeepalive();
  }

  private void scheduleKeepalive() {
    getSystemService(AlarmManager.class).setAndAllowWhileIdle(AlarmManager.ELAPSED_REALTIME_WAKEUP,
        SystemClock.elapsedRealtime() + KEEPALIVE_MS, keepaliveIntent());
  }

  private void keepalive() {
    PowerManager.WakeLock wl = getSystemService(PowerManager.class).newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "fmpilot:rivian");
    wl.acquire(20_000);  // long enough to ping, or to notice a dead connection and reconnect
    RivianSocket s = socket;
    new Thread(() -> {
      // the last keep-alive's ping got no answer (or nothing is connected): reconnect
      boolean stale = s == null || System.currentTimeMillis() - s.lastRxMs > KEEPALIVE_MS + 120_000;
      if (stale || !s.ping()) {
        if (s != null) s.close();
        if (loop != null) loop.interrupt();
      }
    }).start();
  }

  private void watchNetwork() {
    final boolean[] lost = {false};
    netCb = new ConnectivityManager.NetworkCallback() {
      @Override
      public void onLost(Network n) {
        lost[0] = true;
      }

      @Override
      public void onAvailable(Network n) {
        if (!lost[0]) return;  // the first callback is the current network
        lost[0] = false;
        RivianSocket s = socket;  // reconnect at once on the new network (e.g. home Wi-Fi -> LTE)
        if (s != null) s.close();
        if (loop != null) loop.interrupt();
      }
    };
    getSystemService(ConnectivityManager.class).registerDefaultNetworkCallback(netCb);
  }

  // ---- status + notification ----
  private void setStatus(String s) {
    String t = new java.text.SimpleDateFormat("HH:mm", Locale.US).format(new java.util.Date());
    Comma.prefs(this).edit().putString("rv_status", t + "  " + s).apply();
  }

  private void update(String text) {
    getSystemService(NotificationManager.class).notify(NOTE_ID, note(text));
  }

  private Notification note(String text) {
    NotificationManager nm = getSystemService(NotificationManager.class);
    if (nm.getNotificationChannel(CHANNEL) == null) {
      nm.createNotificationChannel(new NotificationChannel(CHANNEL, "Rivian navigation", NotificationManager.IMPORTANCE_LOW));
    }
    PendingIntent open = PendingIntent.getActivity(this, 0, new Intent(this, MainActivity.class), PendingIntent.FLAG_IMMUTABLE);
    return new Notification.Builder(this, CHANNEL)
        .setSmallIcon(android.R.drawable.ic_menu_directions)
        .setContentTitle("FM Pilot")
        .setContentText(text)
        .setContentIntent(open)
        .setOngoing(true)
        .build();
  }
}
