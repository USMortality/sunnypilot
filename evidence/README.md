# Route-aware speed V1 evidence

The browser preview was captured locally against the stored fixture route with no route-service credentials. The screenshots
were captured on implementation commit `9b2b11feb` before that implementation was recreated as one commit on `ben5`
(`fc8d3fda4`). They document fixture-preview presentation only, not live navigation or vehicle behavior.
The legacy 1440x900 and mobile screenshots below use the original San Francisco fixture. The current default is the
V-21 filtered short-limit fixture; its refreshed desktop screenshot is `route-preview-fixture-1440x1000.png` and is
also embedded in the PR description. That fixture follows OSRM/OSM geometry through way 468909404 and onto the
curved motorway-link ramp at way 23388202, so it demonstrates both the filtered short limit and a real curve target.

Current default preview capture: commit `fe8922efd6`; route from 39.4918244,-0.3353381 to 39.4837771,-0.347615,
including the curved exit ramp after the filtered 80 km/h section. The 1440x1000 screenshot shows the fitted
route-distance and used-speed axes.

![Current V-21 curved fixture preview](route-preview-fixture-1440x1000.png)

Capture commit: 9b2b11feb
Route: local preview at / (stored fixture route, start 37.7750,-122.4200 to end 37.83660281,-122.38447988)
Viewport: 1440x900
State: fixture route loaded; A Mapbox posted limits with one gap, B approximate resolver projection, C curve-aware desired speed with 80 km/h manual ceiling

![Desktop fixture preview](route-preview-fixture-1440x900.png)

Capture commit: 9b2b11feb
Route: local preview at / (same stored fixture route)
Viewport: 390x844
State: mobile/responsive layout of the same A/B/C chart and exposed assumptions

![Mobile fixture preview](route-preview-mobile-390x844.png)

Capture commit: 9b2b11feb
Route: local preview at / with non-fixture coordinates (37.7750,-122.4200 to 37.9000,-122.3000)
Viewport: 1440x900
State: no route-service credentials; backend reports the credential/status message and draws no fabricated route

![No credentials state](route-preview-no-credentials-1440x900.png)

## Destination UI

The mici on-road UI could not be run in this local checkout: the raylib runtime, display, and built cereal/msgq
transport are not available here. The destination button, coordinate dialog, route status and posted-limit display
are covered by compile/static checks and the pure destination/status tests; no destination-UI screenshot was captured.
