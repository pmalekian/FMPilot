package com.fmpilot.app;

import android.app.Application;

/** Catches a crash anywhere in the app (screen, Follow service, receivers) so the next launch can show it. */
public class FmApp extends Application {
  @Override
  public void onCreate() {
    super.onCreate();
    CrashLog.install(this);
  }
}
