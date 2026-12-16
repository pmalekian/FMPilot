package com.fmpilot.app;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;

/** Restarts "Follow Rivian navigation" after a phone restart or an app update, if it was on. */
public class BootReceiver extends BroadcastReceiver {
  @Override
  public void onReceive(Context c, Intent i) {
    String a = i.getAction();
    if (!Intent.ACTION_BOOT_COMPLETED.equals(a) && !Intent.ACTION_MY_PACKAGE_REPLACED.equals(a)) return;
    if (!RivianService.following(c)) return;
    try {
      c.startForegroundService(new Intent(c, RivianService.class));
    } catch (RuntimeException e) {  // Android refused a background start; it starts when FM Pilot is opened
      CrashLog.save(c, "Restarting Follow after a restart or update", e);
    }
  }
}
