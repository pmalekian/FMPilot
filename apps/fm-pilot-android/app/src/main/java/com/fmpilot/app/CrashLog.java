package com.fmpilot.app;

import android.content.Context;

import java.io.PrintWriter;
import java.io.StringWriter;

/** Keeps the last crash's stack trace (app-private) so FM Pilot can show it on screen instead of just closing. */
public final class CrashLog {
  private CrashLog() {}

  public static void install(Context c) {
    Context app = c.getApplicationContext();
    Thread.UncaughtExceptionHandler prev = Thread.getDefaultUncaughtExceptionHandler();
    if (prev instanceof Handler) return;
    Thread.setDefaultUncaughtExceptionHandler(new Handler(app, prev));
  }

  public static void save(Context c, String where, Throwable t) {
    StringWriter w = new StringWriter();
    t.printStackTrace(new PrintWriter(w));
    String s = where + " (FM Pilot " + BuildInfo.version(c) + ", Android " + android.os.Build.VERSION.RELEASE + ")\n" + w;
    Comma.prefs(c).edit().putString("crash", s.length() > 6000 ? s.substring(0, 6000) : s).commit();
  }

  public static String take(Context c) {
    String s = Comma.prefs(c).getString("crash", "");
    if (!s.isEmpty()) Comma.prefs(c).edit().remove("crash").apply();
    return s;
  }

  static final class Handler implements Thread.UncaughtExceptionHandler {
    private final Context app;
    private final Thread.UncaughtExceptionHandler prev;

    Handler(Context app, Thread.UncaughtExceptionHandler prev) {
      this.app = app;
      this.prev = prev;
    }

    @Override
    public void uncaughtException(Thread th, Throwable e) {
      try {
        save(app, "Crash in thread " + th.getName(), e);
      } catch (Throwable ignored) {
        // never fail while failing
      }
      if (prev != null) prev.uncaughtException(th, e);
    }
  }

  static final class BuildInfo {
    static String version(Context c) {
      try {
        return c.getPackageManager().getPackageInfo(c.getPackageName(), 0).versionName;
      } catch (Exception e) {
        return "?";
      }
    }
  }
}
