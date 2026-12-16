import com.fmpilot.app.RivianApi;
import com.fmpilot.app.RivianSocket;
import com.fmpilot.app.RivianTrip;

import org.json.JSONObject;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Base64;

/**
 * Desktop check of the app's Rivian code (no Android needed):
 *   decode <capture.jsonl>        print the next stop for each trip_info in a capture from rivian_nav_watch.py
 *   live <session.json> [seconds] list vehicles and watch the navigation topics with the app's web socket client
 * Build + run: see README ("Rivian navigation").
 */
public class RivianCheck {
  public static void main(String[] a) throws Exception {
    if (a[0].equals("decode")) {
      for (String l : Files.readAllLines(Path.of(a[1]))) {
        JSONObject r = new JSONObject(l);
        if (!r.getString("rvm").endsWith("trip_info")) continue;
        byte[] raw = Base64.getDecoder().decode(r.optString("b64", ""));
        StringBuilder sb = new StringBuilder(raw.length + " bytes:");
        for (RivianTrip.Stop s : RivianTrip.stops(raw)) sb.append(String.format(" [%s %.5f,%.5f eta %d]", s.name, s.lat, s.lon, s.etaEpochS));
        System.out.println(sb);
      }
      return;
    }
    JSONObject j = new JSONObject(Files.readString(Path.of(a[1])));
    RivianApi.Session s = new RivianApi.Session();
    s.csrf = j.optString("csrf", "");
    s.app = j.optString("app", "");
    s.user = j.getString("user");
    var vs = RivianApi.vehicles(s);
    for (var v : vs) System.out.println("vehicle " + v.id + " " + v);
    long secs = a.length > 2 ? Long.parseLong(a[2]) : 60;
    RivianSocket ws = new RivianSocket(s.user, vs.get(0).id, new String[] {"navigation.navigation_service.trip_info"},
        new RivianSocket.Listener() {
          public void onReady() { System.out.println("subscribed"); }
          public void onMessage(String rvm, byte[] p) {
            System.out.println(rvm + " " + p.length + " bytes, stops " + RivianTrip.stops(p).size());
          }
        });
    Thread t = new Thread(() -> { try { Thread.sleep(secs * 1000); } catch (InterruptedException e) { } ws.close(); });
    t.setDaemon(true);
    t.start();
    try { ws.run(); } catch (Exception e) { System.out.println("ended: " + e); }
  }
}
