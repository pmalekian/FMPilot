package com.fmpilot.app;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;

/** The 5-minute keep-alive alarm: pings Rivian's connection on a dozing phone (RivianService). */
public class KeepaliveReceiver extends BroadcastReceiver {
  @Override
  public void onReceive(Context c, Intent i) {
    if (RivianService.ACTION_KEEPALIVE.equals(i.getAction())) RivianService.onKeepalive();
  }
}
