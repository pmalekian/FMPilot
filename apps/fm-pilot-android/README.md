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
