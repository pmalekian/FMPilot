package com.fmpilot.app;

import android.app.Activity;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.text.InputType;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

/** Settings: the comma's dongle ID and a comma connect token; test, clear destination, how to use. */
public class MainActivity extends Activity {
  private TextView status;

  @Override
  protected void onCreate(Bundle b) {
    super.onCreate(b);
    int pad = (int) (16 * getResources().getDisplayMetrics().density);
    LinearLayout col = new LinearLayout(this);
    col.setOrientation(LinearLayout.VERTICAL);
    col.setPadding(pad, pad, pad, pad);

    TextView title = new TextView(this);
    title.setText("FM Pilot");
    title.setTextSize(24);
    col.addView(title);

    TextView how = new TextView(this);
    how.setText("In Google Maps, open a place or a route, tap Share, and pick FM Pilot. The destination goes to your "
        + "comma's navigation (Sunnylink > Developer > Navigation must be on). If the comma is off, it waits up to 15 "
        + "minutes for it to come online.\n");
    col.addView(how);

    EditText dongle = field(col, "Dongle ID (comma connect > device)", Comma.dongle(this), false);
    EditText token = field(col, "comma connect token (from jwt.comma.ai)", Comma.token(this), true);

    Button jwt = new Button(this);
    jwt.setText("Get a token (jwt.comma.ai)");
    jwt.setOnClickListener(v -> startActivity(new Intent(Intent.ACTION_VIEW, Uri.parse("https://jwt.comma.ai"))));
    col.addView(jwt);

    Button save = new Button(this);
    save.setText("Save and test");
    save.setOnClickListener(v -> {
      Comma.prefs(this).edit().putString("dongle", dongle.getText().toString().trim())
          .putString("token", token.getText().toString().trim()).apply();
      run("Testing...", () -> Comma.ping(this));
    });
    col.addView(save);

    Button clear = new Button(this);
    clear.setText("Clear the comma's destination");
    clear.setOnClickListener(v -> run("Clearing...", () -> Comma.clearDestination(this)));
    col.addView(clear);

    status = new TextView(this);
    status.setPadding(0, pad, 0, 0);
    String last = Comma.prefs(this).getString("last", "");
    status.setText(last.isEmpty() ? "" : "Last: " + last);
    col.addView(status);

    ScrollView sv = new ScrollView(this);
    sv.addView(col);
    setContentView(sv);
  }

  private EditText field(LinearLayout col, String hint, String value, boolean secret) {
    TextView l = new TextView(this);
    l.setText(hint);
    col.addView(l);
    EditText e = new EditText(this);
    e.setSingleLine(true);
    e.setText(value);
    if (secret) e.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
    col.addView(e);
    return e;
  }

  interface Job {
    Comma.Result go();
  }

  private void run(String busy, Job job) {
    status.setText(busy);
    new Thread(() -> {
      Comma.Result r = job.go();
      runOnUiThread(() -> status.setText(r.message));
    }).start();
  }
}
