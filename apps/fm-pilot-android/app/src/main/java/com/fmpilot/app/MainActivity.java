package com.fmpilot.app;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.res.Configuration;
import android.graphics.Color;
import android.graphics.Rect;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.PowerManager;
import android.provider.Settings;
import android.text.InputType;
import android.text.TextUtils;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.inputmethod.EditorInfo;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Switch;
import android.widget.TextView;

import java.util.List;

/**
 * FM Pilot's one screen, in cards: status, Rivian navigation (sign in, Follow), Google Maps sharing, and the comma
 * connection (dongle ID + comma connect token). Plain views, no libraries. Handles the keyboard itself (the app draws
 * edge to edge on Android 15+): the keyboard's height pads the scroll view and the focused field is scrolled into view.
 */
public class MainActivity extends Activity {
  private final RivianApi.Session pending = new RivianApi.Session();
  private final Handler ui = new Handler(Looper.getMainLooper());
  private float dp;
  private boolean night;
  private int bg, card, field, text, muted, accent, onAccent, good, warn, bad;

  private ScrollView scroll;
  private TextView statusDot, statusTitle, statusDetail, commaLine;
  private View rvSignedOut, rvCodeRow, rvSignedIn, commaForm, bgButton;
  private TextView rvTruck, rvMsg, commaMsg, commaSummary;
  private Switch rvFollow;
  private TextView rvComma;
  private View rvOffComma;
  private volatile org.json.JSONObject commaRivian;  // the comma's fmRivianNavStatus, polled every 30 s
  private long commaPolled;
  private Button commaEdit;

  private final Runnable tick = new Runnable() {
    @Override
    public void run() {
      if (statusTitle == null || scroll == null) return;  // the error screen is up
      try {
        if (Comma.prefs(MainActivity.this).getBoolean("rv_on_comma", false) && System.currentTimeMillis() - commaPolled > 30_000) pollComma();
        refresh();
      } catch (Throwable t) {
        CrashLog.save(MainActivity.this, "Updating the screen", t);
        showError("FM Pilot hit an error updating its screen. Please send this:", CrashLog.take(MainActivity.this));
        return;
      }
      ui.postDelayed(this, 2000);
    }
  };

  @Override
  protected void onCreate(Bundle b) {
    super.onCreate(b);
    CrashLog.install(this);
    String crash = CrashLog.take(this);
    try {
      build();
      if (!crash.isEmpty()) showError("FM Pilot crashed last time. Please send this to Frankie's PC session:", crash);
    } catch (Throwable t) {
      CrashLog.save(this, "Opening the screen", t);
      showError("FM Pilot hit an error opening its screen. Please send this:", CrashLog.take(this));
    }
  }

  /** a plain screen with the error and a Share button, for when the normal screen can't be built */
  private void showError(String what, String trace) {
    ui.removeCallbacks(tick);
    int pad = (int) (16 * getResources().getDisplayMetrics().density);
    LinearLayout col = new LinearLayout(this);
    col.setOrientation(LinearLayout.VERTICAL);
    col.setPadding(pad, pad * 3, pad, pad * 3);
    TextView t = new TextView(this);
    t.setText(what);
    t.setTextSize(17);
    col.addView(t);
    Button share = new Button(this);
    share.setText("Share the error");
    share.setOnClickListener(v -> startActivity(Intent.createChooser(new Intent(Intent.ACTION_SEND).setType("text/plain")
        .putExtra(Intent.EXTRA_TEXT, trace), "Share the error")));
    col.addView(share);
    Button again = new Button(this);
    again.setText("Open FM Pilot normally");
    again.setOnClickListener(v -> recreate());
    col.addView(again);
    TextView tr = new TextView(this);
    tr.setText(trace);
    tr.setTextSize(12);
    tr.setTextIsSelectable(true);
    col.addView(tr);
    ScrollView sv = new ScrollView(this);
    sv.addView(col);
    setContentView(sv);
    scroll = null;
  }

  private void build() {
    dp = getResources().getDisplayMetrics().density;
    night = (getResources().getConfiguration().uiMode & Configuration.UI_MODE_NIGHT_MASK) == Configuration.UI_MODE_NIGHT_YES;
    bg = night ? 0xFF0E1114 : 0xFFF3F5F7;
    card = night ? 0xFF1A1F25 : 0xFFFFFFFF;
    field = night ? 0xFF252B33 : 0xFFEDF0F3;
    text = night ? 0xFFF2F4F6 : 0xFF14181C;
    muted = night ? 0xFF9AA3AD : 0xFF5E6770;
    accent = night ? 0xFF5CC8FF : 0xFF0A6FD6;
    onAccent = night ? 0xFF04121C : 0xFFFFFFFF;
    good = 0xFF3DD68C;
    warn = 0xFFF5B83D;
    bad = 0xFFF0605D;
    getWindow().setStatusBarColor(Color.TRANSPARENT);
    getWindow().setNavigationBarColor(Color.TRANSPARENT);
    if (Build.VERSION.SDK_INT >= 30) {
      getWindow().setDecorFitsSystemWindows(false);  // edge to edge on every version: the insets below pad the content
    }
    if (getActionBar() != null) getActionBar().hide();

    LinearLayout col = new LinearLayout(this);
    col.setOrientation(LinearLayout.VERTICAL);
    int side = px(16);
    col.setPadding(side, px(8), side, px(24));

    TextView title = label("FM Pilot", 30, text, true);
    title.setPadding(px(4), px(12), 0, 0);
    col.addView(title);
    TextView sub = label("Navigation for your comma", 15, muted, false);
    sub.setPadding(px(4), 0, 0, px(12));
    col.addView(sub);

    col.addView(statusCard());
    col.addView(rivianCard());
    col.addView(mapsCard());
    col.addView(commaCard());

    scroll = new ScrollView(this);
    scroll.setBackgroundColor(bg);
    scroll.setClipToPadding(false);
    scroll.setFillViewport(true);
    scroll.addView(col);
    scroll.setOnApplyWindowInsetsListener((v, insets) -> {
      int top, bottom;
      if (Build.VERSION.SDK_INT >= 30) {
        top = insets.getInsets(WindowInsets.Type.systemBars()).top;
        bottom = Math.max(insets.getInsets(WindowInsets.Type.systemBars()).bottom, insets.getInsets(WindowInsets.Type.ime()).bottom);
      } else {
        top = insets.getSystemWindowInsetTop();
        bottom = insets.getSystemWindowInsetBottom();
      }
      v.setPadding(0, top, 0, bottom);
      ui.post(this::showFocused);
      return insets;
    });
    setContentView(scroll);
    // after setContentView: before it there's no window decor yet (Android 17 throws)
    if (Build.VERSION.SDK_INT >= 30) {
      WindowInsetsController bars = getWindow().getDecorView().getWindowInsetsController();
      int light = WindowInsetsController.APPEARANCE_LIGHT_STATUS_BARS | WindowInsetsController.APPEARANCE_LIGHT_NAVIGATION_BARS;
      if (bars != null) bars.setSystemBarsAppearance(night ? 0 : light, light);
    }
    scroll.requestApplyInsets();
  }

  @Override
  protected void onResume() {
    super.onResume();
    if (RivianService.following(this)) {  // e.g. Android refused to restart it after an update
      try {
        startForegroundService(new Intent(this, RivianService.class));
      } catch (RuntimeException e) {
        CrashLog.save(this, "Starting Follow", e);
      }
    }
    ui.post(tick);
  }

  @Override
  protected void onPause() {
    ui.removeCallbacks(tick);
    super.onPause();
  }

  // ---------- cards ----------
  private View statusCard() {
    LinearLayout c = card();
    LinearLayout row = new LinearLayout(this);
    row.setGravity(Gravity.CENTER_VERTICAL);
    statusDot = new TextView(this);
    statusDot.setBackground(round(muted, 6));
    row.addView(statusDot, new LinearLayout.LayoutParams(px(12), px(12)));
    statusTitle = label("", 19, text, true);
    statusTitle.setPadding(px(10), 0, 0, 0);
    row.addView(statusTitle);
    c.addView(row);
    statusDetail = label("", 15, muted, false);
    statusDetail.setPadding(0, px(6), 0, 0);
    c.addView(statusDetail);
    commaLine = label("", 13, muted, false);
    commaLine.setPadding(0, px(8), 0, 0);
    c.addView(commaLine);
    return c;
  }

  private View rivianCard() {
    LinearLayout c = card();
    c.addView(heading("Rivian navigation"));
    c.addView(body("Navigate on the truck's own map and the comma gets the destination and Rivian's route by itself."));

    LinearLayout out = vertical();
    EditText email = input("Rivian email", Comma.prefs(this).getString("rv_email", ""),
        InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_EMAIL_ADDRESS);
    EditText pw = input("Password", "", InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
    out.addView(email);
    out.addView(pw);
    Button login = primary("Log in to Rivian");
    out.addView(login);
    LinearLayout code = vertical();
    code.addView(body("Rivian sent you a code."));
    EditText otp = input("6-digit code", "", InputType.TYPE_CLASS_NUMBER);
    code.addView(otp);
    Button verify = primary("Verify code");
    code.addView(verify);
    code.setVisibility(View.GONE);
    out.addView(code);
    out.addView(small("Your password isn't stored, only Rivian's sign-in session, on this phone."));
    c.addView(out);
    rvSignedOut = out;
    rvCodeRow = code;

    LinearLayout in = vertical();
    rvTruck = label("", 16, text, true);
    rvTruck.setPadding(0, px(4), 0, px(4));
    in.addView(rvTruck);
    in.addView(body("Best: let the comma follow the truck itself, no phone needed. Send it your Rivian sign-in once, "
        + "then turn on Sunnylink > Developer > Follow Rivian Navigation."));
    Button toComma = primary("Send sign-in to the comma");
    toComma.setOnClickListener(v -> {
      SharedPreferences pr = Comma.prefs(this);
      busy(toComma, true, "Sending...");
      new Thread(() -> {
        Comma.Result r = Comma.sendRivianSession(this, pr.getString("rv_user", ""), pr.getString("rv_vehicle", ""));
        if (r.ok) {
          pr.edit().putBoolean("rv_on_comma", true).apply();
          RivianService.stop(this);  // the comma follows now; the phone would only send the same thing twice
        }
        ui.post(() -> {
          busy(toComma, false, "Send sign-in to the comma");
          rvMsg.setText(r.message);
          rvMsg.setTextColor(r.ok ? good : bad);
          refresh();
          pollComma();
        });
      }).start();
    });
    in.addView(toComma);
    rvComma = label("", 14, muted, false);
    rvComma.setPadding(0, px(4), 0, px(8));
    in.addView(rvComma);
    Button offComma = text("Remove the sign-in from the comma");
    offComma.setOnClickListener(v -> new Thread(() -> {
      Comma.Result r = Comma.clearRivianSession(this);
      if (r.ok) Comma.prefs(this).edit().putBoolean("rv_on_comma", false).apply();
      ui.post(() -> {
        rvMsg.setText(r.message);
        commaRivian = null;
        refresh();
      });
    }).start());
    in.addView(offComma);
    rvOffComma = offComma;
    in.addView(small("Or follow on this phone instead:"));
    rvFollow = new Switch(this);
    rvFollow.setText("Follow on this phone");
    rvFollow.setTextSize(17);
    rvFollow.setTextColor(text);
    rvFollow.setPadding(0, px(10), 0, px(10));
    rvFollow.setOnClickListener(v -> {
      if (rvFollow.isChecked()) {
        if (Build.VERSION.SDK_INT >= 33) requestPermissions(new String[] {Manifest.permission.POST_NOTIFICATIONS}, 1);
        RivianService.start(this);
      } else {
        RivianService.stop(this);
      }
      refresh();
    });
    in.addView(rvFollow);
    in.addView(check("Send Rivian's route, so the comma takes the same roads", "rv_send_route"));
    in.addView(check("Clear the comma's destination when Rivian navigation ends", "rv_clear_on_end"));
    Button bgb = secondary("Let FM Pilot run in the background");
    bgb.setOnClickListener(v -> startActivity(new Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS,
        Uri.parse("package:" + getPackageName()))));
    in.addView(bgb);
    bgButton = bgb;
    Button logout = text("Log out of Rivian");
    logout.setOnClickListener(v -> {
      RivianService.stop(this);
      Comma.prefs(this).edit().remove("rv_user").remove("rv_csrf").remove("rv_app").remove("rv_vehicle")
          .remove("rv_vehicle_name").remove("rv_last").remove("rv_status").apply();
      rvMsg.setText("");
      refresh();
    });
    in.addView(logout);
    c.addView(in);
    rvSignedIn = in;

    rvMsg = label("", 14, muted, false);
    rvMsg.setPadding(0, px(6), 0, 0);
    c.addView(rvMsg);

    pw.setImeOptions(EditorInfo.IME_ACTION_GO);
    pw.setOnEditorActionListener((v, id, e) -> login.performClick());
    otp.setImeOptions(EditorInfo.IME_ACTION_DONE);
    otp.setOnEditorActionListener((v, id, e) -> verify.performClick());
    login.setOnClickListener(v -> {
      String e = email.getText().toString().trim(), p = pw.getText().toString();
      if (e.isEmpty() || p.isEmpty()) {
        rvMsg.setText("Enter your Rivian email and password.");
        return;
      }
      Comma.prefs(this).edit().putString("rv_email", e).apply();
      busy(login, true, "Signing in...");
      rvMsg.setText("");
      new Thread(() -> {
        String m;
        boolean needCode = false;
        try {
          if (RivianApi.login(pending, e, p)) m = finishSignIn();
          else {
            m = "";
            needCode = true;
          }
        } catch (Exception ex) {
          m = "Sign-in failed: " + ex.getMessage();
        }
        String fm = m;
        boolean fc = needCode;
        ui.post(() -> {
          busy(login, false, "Log in to Rivian");
          pw.setText("");
          rvMsg.setText(fm);
          if (fc) {
            rvCodeRow.setVisibility(View.VISIBLE);
            otp.requestFocus();
          }
          refresh();
        });
      }).start();
    });
    verify.setOnClickListener(v -> {
      String code1 = otp.getText().toString();
      busy(verify, true, "Checking...");
      new Thread(() -> {
        String m;
        try {
          RivianApi.verifyCode(pending, code1);
          m = finishSignIn();
        } catch (Exception ex) {
          m = "Code not accepted: " + ex.getMessage();
        }
        String fm = m;
        ui.post(() -> {
          busy(verify, false, "Verify code");
          otp.setText("");
          rvMsg.setText(fm);
          refresh();
        });
      }).start();
    });
    return c;
  }

  private View mapsCard() {
    LinearLayout c = card();
    c.addView(heading("Google Maps"));
    c.addView(body("Open a place or a route, tap Share and pick FM Pilot. If the comma is off, the destination waits up "
        + "to 15 minutes for it."));
    return c;
  }

  private View commaCard() {
    LinearLayout c = card();
    LinearLayout head = new LinearLayout(this);
    head.setGravity(Gravity.CENTER_VERTICAL);
    TextView h = heading("comma");
    head.addView(h, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));
    commaEdit = text("Edit");
    head.addView(commaEdit);
    c.addView(head);
    commaSummary = body("");
    c.addView(commaSummary);

    LinearLayout form = vertical();
    form.addView(body("Needs Sunnylink > Developer > Navigation on."));
    EditText dongle = input("Dongle ID (comma connect > device)", Comma.dongle(this), InputType.TYPE_CLASS_TEXT);
    EditText token = input("comma connect token", Comma.token(this), InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
    form.addView(dongle);
    form.addView(token);
    Button jwt = text("Get a token at jwt.comma.ai");
    jwt.setOnClickListener(v -> startActivity(new Intent(Intent.ACTION_VIEW, Uri.parse("https://jwt.comma.ai"))));
    form.addView(jwt);
    Button save = primary("Save and test");
    form.addView(save);
    c.addView(form);
    commaForm = form;

    Button clear = secondary("Clear the comma's destination");
    c.addView(clear);
    commaMsg = label("", 14, muted, false);
    commaMsg.setPadding(0, px(6), 0, 0);
    c.addView(commaMsg);

    boolean set = !Comma.dongle(this).isEmpty() && !Comma.token(this).isEmpty();
    form.setVisibility(set ? View.GONE : View.VISIBLE);
    commaEdit.setVisibility(set ? View.VISIBLE : View.GONE);
    commaEdit.setOnClickListener(v -> {
      boolean open = form.getVisibility() == View.VISIBLE;
      form.setVisibility(open ? View.GONE : View.VISIBLE);
      commaEdit.setText(open ? "Edit" : "Done");
    });
    save.setOnClickListener(v -> {
      Comma.prefs(this).edit().putString("dongle", dongle.getText().toString().trim())
          .putString("token", token.getText().toString().trim()).apply();
      job(save, "Testing...", "Save and test", () -> Comma.ping(this), r -> {
        if (r.ok) {
          form.setVisibility(View.GONE);
          commaEdit.setVisibility(View.VISIBLE);
          commaEdit.setText("Edit");
        }
      });
    });
    clear.setOnClickListener(v -> job(clear, "Clearing...", "Clear the comma's destination", () -> Comma.clearDestination(this), r -> {}));
    return c;
  }

  private void pollComma() {
    commaPolled = System.currentTimeMillis();
    new Thread(() -> {
      org.json.JSONObject st = Comma.rivianStatus(this);
      if (st != null) commaRivian = st;
      ui.post(this::refresh);
    }).start();
  }

  // ---------- state ----------
  private String finishSignIn() throws Exception {
    List<RivianApi.Vehicle> vs = RivianApi.vehicles(pending);
    if (vs.isEmpty()) return "Signed in, but there's no vehicle on this Rivian account.";
    RivianApi.Vehicle v = vs.get(0);
    Comma.prefs(this).edit().putString("rv_user", pending.user).putString("rv_csrf", pending.csrf)
        .putString("rv_app", pending.app).putString("rv_vehicle", v.id).putString("rv_vehicle_name", v.toString()).apply();
    ui.post(() -> rvCodeRow.setVisibility(View.GONE));
    return "Signed in. Turn on Follow Rivian navigation.";
  }

  private void refresh() {
    SharedPreferences p = Comma.prefs(this);
    boolean in = !p.getString("rv_user", "").isEmpty();
    boolean following = RivianService.following(this);
    rvSignedOut.setVisibility(in ? View.GONE : View.VISIBLE);
    rvSignedIn.setVisibility(in ? View.VISIBLE : View.GONE);
    rvTruck.setText(p.getString("rv_vehicle_name", ""));
    rvFollow.setChecked(following);
    bgButton.setVisibility(getSystemService(PowerManager.class).isIgnoringBatteryOptimizations(getPackageName()) ? View.GONE : View.VISIBLE);

    boolean onComma = p.getBoolean("rv_on_comma", false);
    rvOffComma.setVisibility(onComma ? View.VISIBLE : View.GONE);
    org.json.JSONObject cr = commaRivian;
    String commaText = "";
    if (onComma) {
      if (cr == null) commaText = "On the comma: checking...";
      else if (!cr.optBoolean("signedIn")) commaText = "On the comma: not signed in. Send the sign-in again.";
      else if (!cr.optBoolean("enabled")) commaText = "On the comma: signed in. Turn on Sunnylink > Developer > Follow Rivian Navigation.";
      else if (!cr.optBoolean("navigation")) commaText = "On the comma: turn on Navigation (Alpha) in Sunnylink too.";
      else commaText = "On the comma: " + cr.optString("status", "running");
    }
    rvComma.setText(commaText);
    rvComma.setVisibility(commaText.isEmpty() ? View.GONE : View.VISIBLE);
    String st = RivianService.status(this);
    String detail = st.length() > 7 ? st.substring(7) : st;  // drop the "HH:mm  " stamp for the headline logic
    int dot;
    String title;
    if (!in) {
      dot = muted;
      title = "Rivian: not signed in";
    } else if (onComma && !following) {
      boolean ready = cr != null && cr.optBoolean("signedIn") && cr.optBoolean("enabled") && cr.optBoolean("navigation");
      dot = cr == null ? muted : ready ? good : warn;
      title = ready ? "The comma follows Rivian navigation" : "Comma setup not finished";
      detail = "";
      st = commaText.replace("On the comma: ", "");
    } else if (!following) {
      dot = muted;
      title = "Rivian: Follow is off";
    } else if (detail.startsWith("Sent") || detail.startsWith("Queued")) {
      dot = good;
      title = "Following Rivian navigation";
    } else if (detail.startsWith("Connected")) {
      dot = good;
      title = "Following Rivian navigation";
    } else if (detail.startsWith("Reconnecting") || detail.isEmpty()) {
      dot = warn;
      title = "Connecting to Rivian...";
    } else {
      dot = detail.contains("expired") || detail.startsWith("Couldn't") ? bad : warn;
      title = "Rivian navigation";
    }
    statusDot.setBackground(round(dot, 6));
    statusTitle.setText(title);
    statusDetail.setText(st.isEmpty() ? (in ? "Turn on Follow below." : "Sign in below to follow the truck's navigation.") : st);
    String last = p.getString("last", "");
    commaLine.setText(last.isEmpty() ? "" : "Last sent to the comma: " + last);
    String dongle = Comma.dongle(this);
    commaSummary.setText(dongle.isEmpty() ? "Not set up yet." : "Device " + dongle);
  }

  // ---------- helpers ----------
  interface Job {
    Comma.Result go();
  }

  interface Done {
    void with(Comma.Result r);
  }

  private void job(Button b, String busyText, String idle, Job j, Done d) {
    busy(b, true, busyText);
    new Thread(() -> {
      Comma.Result r = j.go();
      ui.post(() -> {
        busy(b, false, idle);
        commaMsg.setText(r.message);
        commaMsg.setTextColor(r.ok ? good : bad);
        d.with(r);
        refresh();
      });
    }).start();
  }

  private void busy(Button b, boolean on, String t) {
    b.setEnabled(!on);
    b.setAlpha(on ? 0.6f : 1f);
    b.setText(t);
  }

  /** scroll so the focused field sits above the keyboard */
  private void showFocused() {
    View f = getCurrentFocus();
    if (f == null || scroll == null) return;
    Rect r = new Rect();
    f.getDrawingRect(r);
    scroll.offsetDescendantRectToMyCoords(f, r);
    int visibleBottom = scroll.getScrollY() + scroll.getHeight() - scroll.getPaddingBottom() - px(16);
    int visibleTop = scroll.getScrollY() + scroll.getPaddingTop() + px(16);
    if (r.bottom > visibleBottom) scroll.smoothScrollBy(0, r.bottom - visibleBottom);
    else if (r.top < visibleTop) scroll.smoothScrollBy(0, r.top - visibleTop);
  }

  private int px(float v) {
    return Math.round(v * dp);
  }

  private GradientDrawable round(int color, float radiusDp) {
    GradientDrawable g = new GradientDrawable();
    g.setColor(color);
    g.setCornerRadius(radiusDp * dp);
    return g;
  }

  private LinearLayout card() {
    LinearLayout c = vertical();
    c.setBackground(round(card, 20));
    c.setPadding(px(18), px(16), px(18), px(16));
    c.setElevation(night ? 0 : px(1));
    LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
    lp.bottomMargin = px(12);
    c.setLayoutParams(lp);
    return c;
  }

  private LinearLayout vertical() {
    LinearLayout l = new LinearLayout(this);
    l.setOrientation(LinearLayout.VERTICAL);
    return l;
  }

  private TextView label(String s, float sp, int color, boolean bold) {
    TextView t = new TextView(this);
    t.setText(s);
    t.setTextSize(sp);
    t.setTextColor(color);
    if (bold) t.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL));
    return t;
  }

  private TextView heading(String s) {
    TextView t = label(s, 20, text, true);
    t.setPadding(0, 0, 0, px(4));
    return t;
  }

  private TextView body(String s) {
    TextView t = label(s, 15, muted, false);
    t.setLineSpacing(0, 1.15f);
    t.setPadding(0, 0, 0, px(8));
    return t;
  }

  private TextView small(String s) {
    TextView t = label(s, 13, muted, false);
    t.setPadding(0, px(8), 0, 0);
    return t;
  }

  private EditText input(String hint, String value, int type) {
    EditText e = new EditText(this);
    e.setHint(hint);
    e.setText(value);
    e.setSingleLine(true);  // before the input type: setSingleLine would replace the password masking
    e.setInputType(type);
    e.setEllipsize(TextUtils.TruncateAt.END);
    e.setTextSize(16);
    e.setTextColor(text);
    e.setHintTextColor(muted);
    e.setBackground(round(field, 12));
    e.setPadding(px(14), px(14), px(14), px(14));
    e.setOnFocusChangeListener((v, has) -> {
      if (has) ui.postDelayed(this::showFocused, 350);  // after the keyboard has opened
    });
    LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
    lp.bottomMargin = px(10);
    e.setLayoutParams(lp);
    return e;
  }

  private Button primary(String s) {
    Button b = button(s, accent, onAccent);
    return b;
  }

  private Button secondary(String s) {
    return button(s, field, text);
  }

  private Button button(String s, int fill, int color) {
    Button b = new Button(this);
    b.setText(s);
    b.setAllCaps(false);
    b.setTextSize(16);
    b.setTextColor(color);
    b.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL));
    b.setBackground(round(fill, 26));
    b.setStateListAnimator(null);
    b.setMinHeight(px(52));
    LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, px(52));
    lp.topMargin = px(6);
    lp.bottomMargin = px(4);
    b.setLayoutParams(lp);
    return b;
  }

  private Button text(String s) {
    Button b = new Button(this);
    b.setText(s);
    b.setAllCaps(false);
    b.setTextSize(15);
    b.setTextColor(accent);
    b.setBackground(null);
    b.setStateListAnimator(null);
    b.setGravity(Gravity.CENTER_VERTICAL | Gravity.START);
    b.setPadding(0, px(8), px(8), px(8));
    b.setMinHeight(px(44));
    b.setMinWidth(0);
    b.setMinimumWidth(0);
    return b;
  }

  private CheckBox check(String s, String key) {
    CheckBox c = new CheckBox(this);
    c.setText(s);
    c.setTextSize(15);
    c.setTextColor(text);
    c.setPadding(px(6), px(8), 0, px(8));
    c.setChecked(Comma.prefs(this).getBoolean(key, true));
    c.setOnCheckedChangeListener((v, on) -> Comma.prefs(this).edit().putBoolean(key, on).apply());
    return c;
  }
}
