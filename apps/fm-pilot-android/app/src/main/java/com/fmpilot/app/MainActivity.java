package com.fmpilot.app;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.content.SharedPreferences;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.PowerManager;
import android.provider.Settings;
import android.text.InputType;
import android.view.View;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Switch;
import android.widget.TextView;

import java.util.List;

/**
 * Settings: the comma's dongle ID and a comma connect token; test, clear destination, how to use. Rivian section: sign
 * in to Rivian and turn on "Follow Rivian navigation" (RivianService) so the truck's own navigation reaches the comma.
 */
public class MainActivity extends Activity {
  private TextView status;
  private final RivianApi.Session pending = new RivianApi.Session();
  private final Handler ui = new Handler(Looper.getMainLooper());
  private View rvSignedOut, rvCodeRow, rvSignedIn;
  private TextView rvTruck, rvStatus, rvMsg;
  private Switch rvFollow;
  private final Runnable tick = new Runnable() {
    @Override
    public void run() {
      refreshRivian();
      ui.postDelayed(this, 2000);
    }
  };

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

    rivianSection(col, pad);

    status = new TextView(this);
    status.setPadding(0, pad, 0, 0);
    String last = Comma.prefs(this).getString("last", "");
    status.setText(last.isEmpty() ? "" : "Last: " + last);
    col.addView(status);

    ScrollView sv = new ScrollView(this);
    sv.addView(col);
    setContentView(sv);
  }

  @Override
  protected void onResume() {
    super.onResume();
    ui.post(tick);
  }

  @Override
  protected void onPause() {
    ui.removeCallbacks(tick);
    super.onPause();
  }

  // ---- Rivian navigation ----
  private void rivianSection(LinearLayout col, int pad) {
    TextView h = new TextView(this);
    h.setText("Rivian navigation");
    h.setTextSize(20);
    h.setPadding(0, pad, 0, 0);
    col.addView(h);
    TextView how = new TextView(this);
    how.setText("Sign in with your Rivian account and turn on Follow. When you navigate on the truck's own map, the next "
        + "stop goes to the comma automatically (no sharing needed). Your password isn't stored; only Rivian's sign-in "
        + "session, on this phone.\n");
    col.addView(how);

    LinearLayout out = new LinearLayout(this);
    out.setOrientation(LinearLayout.VERTICAL);
    EditText email = field(out, "Rivian email", Comma.prefs(this).getString("rv_email", ""), false);
    EditText pw = field(out, "Rivian password", "", true);
    Button login = new Button(this);
    login.setText("Log in to Rivian");
    out.addView(login);
    LinearLayout code = new LinearLayout(this);
    code.setOrientation(LinearLayout.VERTICAL);
    EditText otp = field(code, "Code Rivian just sent you", "", false);
    otp.setInputType(InputType.TYPE_CLASS_NUMBER);
    Button verify = new Button(this);
    verify.setText("Verify code");
    code.addView(verify);
    code.setVisibility(View.GONE);
    out.addView(code);
    col.addView(out);
    rvSignedOut = out;
    rvCodeRow = code;

    LinearLayout in = new LinearLayout(this);
    in.setOrientation(LinearLayout.VERTICAL);
    rvTruck = new TextView(this);
    in.addView(rvTruck);
    rvFollow = new Switch(this);
    rvFollow.setText("Follow Rivian navigation");
    rvFollow.setOnClickListener(v -> {
      if (rvFollow.isChecked()) {
        if (Build.VERSION.SDK_INT >= 33) requestPermissions(new String[] {Manifest.permission.POST_NOTIFICATIONS}, 1);
        RivianService.start(this);
      } else {
        RivianService.stop(this);
      }
    });
    in.addView(rvFollow);
    CheckBox clear = new CheckBox(this);
    clear.setText("Clear the comma's destination when Rivian navigation ends");
    clear.setChecked(Comma.prefs(this).getBoolean("rv_clear_on_end", true));
    clear.setOnCheckedChangeListener((v, on) -> Comma.prefs(this).edit().putBoolean("rv_clear_on_end", on).apply());
    in.addView(clear);
    Button bg = new Button(this);
    bg.setText("Let FM Pilot run in the background");
    bg.setOnClickListener(v -> {
      PowerManager pm = getSystemService(PowerManager.class);
      if (pm.isIgnoringBatteryOptimizations(getPackageName())) {
        rvMsg.setText("Already allowed.");
        return;
      }
      startActivity(new Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS, Uri.parse("package:" + getPackageName())));
    });
    in.addView(bg);
    Button logout = new Button(this);
    logout.setText("Log out of Rivian");
    logout.setOnClickListener(v -> {
      RivianService.stop(this);
      Comma.prefs(this).edit().remove("rv_user").remove("rv_csrf").remove("rv_app").remove("rv_vehicle")
          .remove("rv_vehicle_name").remove("rv_last").remove("rv_status").apply();
      refreshRivian();
    });
    in.addView(logout);
    rvStatus = new TextView(this);
    in.addView(rvStatus);
    col.addView(in);
    rvSignedIn = in;

    rvMsg = new TextView(this);
    col.addView(rvMsg);

    login.setOnClickListener(v -> {
      String e = email.getText().toString().trim(), p = pw.getText().toString();
      Comma.prefs(this).edit().putString("rv_email", e).apply();
      rvMsg.setText("Signing in to Rivian...");
      new Thread(() -> {
        String m;
        try {
          if (RivianApi.login(pending, e, p)) {
            m = finishSignIn();
          } else {
            m = "Rivian sent you a code. Enter it below.";
            ui.post(() -> rvCodeRow.setVisibility(View.VISIBLE));
          }
        } catch (Exception ex) {
          m = "Sign-in failed: " + ex.getMessage();
        }
        String fm = m;
        ui.post(() -> {
          pw.setText("");
          rvMsg.setText(fm);
          refreshRivian();
        });
      }).start();
    });
    verify.setOnClickListener(v -> {
      String c = otp.getText().toString();
      rvMsg.setText("Checking the code...");
      new Thread(() -> {
        String m;
        try {
          RivianApi.verifyCode(pending, c);
          m = finishSignIn();
        } catch (Exception ex) {
          m = "Code not accepted: " + ex.getMessage();
        }
        String fm = m;
        ui.post(() -> {
          otp.setText("");
          rvMsg.setText(fm);
          refreshRivian();
        });
      }).start();
    });
  }

  /** after a successful sign-in: pick the truck and save the session (on a worker thread) */
  private String finishSignIn() throws Exception {
    List<RivianApi.Vehicle> vs = RivianApi.vehicles(pending);
    if (vs.isEmpty()) return "Signed in, but there's no vehicle on this Rivian account.";
    RivianApi.Vehicle v = vs.get(0);
    Comma.prefs(this).edit().putString("rv_user", pending.user).putString("rv_csrf", pending.csrf)
        .putString("rv_app", pending.app).putString("rv_vehicle", v.id).putString("rv_vehicle_name", v.toString()).apply();
    ui.post(() -> rvCodeRow.setVisibility(View.GONE));
    return "Signed in. Turn on Follow Rivian navigation.";
  }

  private void refreshRivian() {
    SharedPreferences p = Comma.prefs(this);
    boolean in = !p.getString("rv_user", "").isEmpty();
    rvSignedOut.setVisibility(in ? View.GONE : View.VISIBLE);
    rvSignedIn.setVisibility(in ? View.VISIBLE : View.GONE);
    rvTruck.setText("Truck: " + p.getString("rv_vehicle_name", "?"));
    rvFollow.setChecked(RivianService.following(this));
    String st = RivianService.status(this);
    rvStatus.setText(st.isEmpty() ? "" : "Status: " + st);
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
