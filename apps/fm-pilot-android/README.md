# FM Pilot (Android)

Share a place or a route from Google Maps to the comma's navigation. In Maps: open a place or route, tap Share, pick
**FM Pilot**. The app reads the destination's coordinates from the shared link (a `maps.app.goo.gl` short link is
followed to the full Maps URL; no Google API key, nothing geocoded) and sends them to the comma through comma connect's
athena relay (`setNavDestination`, the same RPC the comma's athenad exposes), so it works wherever the comma is online,
Wi-Fi or LTE. If the comma is offline, athena holds the request for 15 minutes (`expiry`).

- Setup (once): dongle ID and a comma connect token (jwt.comma.ai), stored in app-private preferences only.
- The comma needs Sunnylink > Developer > Navigation (Alpha) on (`NavigationEnabled`); `NavDestination` is cleared at
  boot and when the truck goes offroad, so share after starting the truck (or within 15 minutes before).
- Plain Java, no libraries. Build: `source ~/opt/jetlink-env.sh && ./gradlew assembleDebug` -> `app/build/outputs/apk/debug/`.
- Parser check without Gradle: see `MapsLink.coordsIn` (place pins `!3d/!4d`, directions `!1d/!2d` last stop, `q=`,
  `geo:`, plain `lat, lon`, `/@lat,lon`).

## Rivian navigation (0.2)

Navigate on the truck's own map and the next stop goes to the comma by itself. In FM Pilot: log in to Rivian (email,
password, then the code Rivian sends), turn on **Follow Rivian navigation**, and tap **Let FM Pilot run in the
background**. A foreground service (notification "FM Pilot") keeps Rivian's subscription web socket
(`wss://api.rivian.com/gql-consumer-subscriptions/graphql`, `parallaxMessages`, topic
`navigation.navigation_service.trip_info`) and on each new next stop calls the same `setNavDestination` as a share.

- Stored (app-private): Rivian session tokens and vehicle id. The password is not stored. Log out clears them.
- Next named stop only (entrance coordinates when the truck gives them); charging stops the truck adds are skipped.
- 0.3: also Rivian's planned route to that stop (`route` param of `setNavDestination`, encoded polyline; option
  "Send Rivian's route", on), sent again when Rivian reroutes (over 150 m off the last one). The comma follows it on
  `fm-sync/evp-rivian-route` (navd `route_vias.py`); an older comma build refuses the param and gets the destination alone.
- 0.3 screen: cards (status, Rivian, Google Maps, comma; the comma form folds away once it works), light/dark colors,
  and the keyboard no longer covers fields (edge to edge; the keyboard height pads the scroll view and the focused
  field is scrolled into view).
  An unchanged stop is sent again after 10 minutes (the comma clears `NavDestination` offroad).
- When Rivian navigation ends, the comma's destination is cleared if it came from Rivian (option; a later Google Maps
  share is never cleared).
- Keep-alive: web socket ping every 30 s while awake, plus an alarm every 5 minutes on a dozing phone; reconnects on
  network change and with backoff (5 s to 5 min); restarts at boot and after an update. A session Rivian rejects turns
  Follow off and says to log in again.
- Desktop check of the Rivian classes (no phone needed), with a session saved by `~/fm-rivian-nav/rivian_nav_watch.py`
  and org.json on the classpath:
  `javac -d /tmp/rc -cp json.jar app/src/main/java/com/fmpilot/app/Rivian{Api,Socket,Trip}.java tools/RivianCheck.java`
  then `java -cp /tmp/rc:json.jar RivianCheck live ~/.config/fm-rivian-nav/session.json 60` (or `decode <capture.jsonl>`).

## Follow on the comma (0.4)

The comma can follow the truck's navigation itself (`fm_rivian_navd` on `fm-sync/evp-rivian-route-tt`, Sunnylink >
Developer > Follow Rivian Navigation, off by default). The app is then only the sign-in: log in to Rivian, tap **Send
sign-in to the comma** (athena `fmSetRivianSession`; the comma keeps it in `/data/fm/rivian_session.json`, 0600, never
logged), and the phone's own Follow turns off. The status card shows the comma's state (`fmRivianNavStatus`, every
30 s). "Remove the sign-in from the comma" calls `fmClearRivianSession`. Sunnylink can't take the login itself: its
settings have no text fields.
