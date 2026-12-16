package com.fmpilot.app;

import android.app.Activity;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.util.Locale;

/** Receives a share from Google Maps (or a geo: link), finds the destination and sends it to the comma. */
public class ShareActivity extends Activity {
  private TextView msg;
  private Button done;

  @Override
  protected void onCreate(Bundle b) {
    super.onCreate(b);
    int pad = (int) (20 * getResources().getDisplayMetrics().density);
    LinearLayout col = new LinearLayout(this);
    col.setOrientation(LinearLayout.VERTICAL);
    col.setPadding(pad, pad, pad, pad);
    TextView t = new TextView(this);
    t.setText("FM Pilot");
    t.setTextSize(20);
    col.addView(t);
    msg = new TextView(this);
    msg.setText("Reading the destination...");
    msg.setPadding(0, pad / 2, 0, pad / 2);
    col.addView(msg);
    done = new Button(this);
    done.setText("OK");
    done.setOnClickListener(v -> finish());
    col.addView(done);
    setContentView(col);

    String text = sharedText(getIntent());
    new Thread(() -> {
      String out;
      try {
        MapsLink.Place p = MapsLink.fromShare(text);
        String where = (p.label.isEmpty() ? "" : p.label + "\n")
            + String.format(Locale.US, "%.6f, %.6f", p.lat, p.lon);
        show("Sending to the comma:\n" + where);
        Comma.Result r = Comma.setDestination(this, p.lat, p.lon);
        out = (r.ok ? (r.queued ? "Queued" : "Sent") : "Not sent") + "\n" + where + "\n\n" + r.message;
        if (r.ok) {
          Comma.prefs(this).edit().putString("last", where.replace('\n', ' ')).apply();
          RivianService.forgetSent(this);  // ending Rivian navigation must not clear this destination
        }
      } catch (Exception e) {
        out = "Not sent\n\n" + e.getMessage();
      }
      show(out);
    }).start();
  }

  private void show(String s) {
    runOnUiThread(() -> msg.setText(s));
  }

  static String sharedText(Intent i) {
    if (i == null) return "";
    if (Intent.ACTION_SEND.equals(i.getAction())) {
      String s = i.getStringExtra(Intent.EXTRA_TEXT);
      String subj = i.getStringExtra(Intent.EXTRA_SUBJECT);
      return (subj != null && (s == null || !s.contains(subj)) ? subj + "\n" : "") + (s == null ? "" : s);
    }
    Uri u = i.getData();
    return u == null ? "" : u.toString();
  }
}
