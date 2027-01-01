# 3X navigation panel place-search UI evidence

Captured locally with the headless raylib fixture for the big-UI Navigation settings panel
(`NavigationLayout`) at the 3X big-UI resolution. The fixture stubs the submaster/params plumbing and supplies five
deterministic search results around Karlsruhe; no network or device services were used. The panel is rendered in the
same content rect used by `SettingsLayoutSP`; the surrounding settings shell/sidebar was not instantiated in the
fixture because sibling panels require device params and hardware.

Tested commit: `fde0d5002a1dc44f66ac921026b83f99ef5d570b`

## Search screen

Tested commit: `fde0d5002a1dc44f66ac921026b83f99ef5d570b`
Route: 3X Settings > Navigation panel (NavigationLayout destination screen)
Viewport: 2160x1080
State: initial search screen with the place-search entry, one-line online/not-stored privacy note, status line, and latitude/longitude fallback fields

![3X navigation search screen](navigation-panel-search-2160x1080.png)

## Route turn hints toggle

Tested commit: `fad67b87a2ac9ff9bdcf4a37b180f89f325b8af4`
Route: 3X Settings > Navigation panel (NavigationLayout destination screen)
Viewport: 2160x1080
State: default enabled state after opening the panel; the "Route turn hints to model" toggle sits directly below the place-search entry and privacy note, above the status and destination coordinate controls

![3X navigation route turn hints toggle](navigation-panel-route-turn-hints-2160x1080.png)

## Populated result list

Tested commit: `fde0d5002a1dc44f66ac921026b83f99ef5d570b`
Route: 3X Settings > Navigation panel (NavigationLayout destination screen)
Viewport: 2160x1080
State: populated result list after submitting "Karlsruhe Hbf", scrolled to show the five-result cap with place names, short addresses, and distance from the car

![3X navigation populated result list](navigation-panel-results-2160x1080.png)

## Destination set

Tested commit: `fde0d5002a1dc44f66ac921026b83f99ef5d570b`
Route: 3X Settings > Navigation panel (NavigationLayout destination screen)
Viewport: 2160x1080
State: after tapping the first result, the status line shows "destination set — requesting route"

![3X navigation destination set status](navigation-panel-destination-set-2160x1080.png)

Tested commit: `fde0d5002a1dc44f66ac921026b83f99ef5d570b`
Route: 3X Settings > Navigation panel (NavigationLayout destination screen)
Viewport: 2160x1080
State: after tapping the first result, latitude and longitude fields are filled from the selected place

![3X navigation destination fields filled](navigation-panel-destination-fields-2160x1080.png)

## Validation

Commands run and results:

- `PYTHONPATH=<local>/pydeps:.:opendbc_repo python3 -m pytest openpilot/selfdrive/navigation/tests/test_geocode.py openpilot/selfdrive/navigation/tests/test_destination.py openpilot/selfdrive/navigation/tests/test_route_status.py openpilot/selfdrive/ui/mici/tests/test_destination_search.py openpilot/selfdrive/ui/mici/tests/test_destination_dialog.py openpilot/selfdrive/ui/sunnypilot/tests/test_navigation_layout.py -q` → **40 passed**
- `PYTHONPATH=<local>/pydeps python3 -m pytest openpilot/selfdrive/ui/sunnypilot/tests/test_navigation_layout.py -q` → **7 passed**
- `PYTHONPATH=.:opendbc_repo python3 -m pytest openpilot/selfdrive/navigation/tests/test_route_turn_intent.py openpilot/sunnypilot/modeld_v2/tests/test_route_turn_intent.py -q` → **29 passed**
- `ruff check openpilot/selfdrive/ui/sunnypilot/layouts/settings/navigation.py openpilot/selfdrive/ui/sunnypilot/layouts/settings/settings.py openpilot/selfdrive/ui/sunnypilot/tests/test_navigation_layout.py openpilot/selfdrive/navigation/route_turn_intent.py openpilot/selfdrive/navigation/tests/test_route_turn_intent.py openpilot/selfdrive/modeld/modeld.py openpilot/sunnypilot/modeld_v2/modeld.py openpilot/sunnypilot/modeld_v2/tests/test_route_turn_intent.py` → **All checks passed**
- `git diff --check` → **clean**
- Local headless raylib capture script → five screenshots committed above, including the route turn hints toggle

Steps skipped:

- Full repository test/build suite was not run, per job constraints.
- Params-backed navigation tests that need `openpilot/common/libparams_c.so` cannot be collected on this x86_64 host because the checked-in library is aarch64; the existing destination, geocode, route-status, and mici destination tests ran and passed.
- Live Mapbox and Nominatim calls were not made; search behavior is covered with fake search functions and deterministic fixtures.
- Physical-device/manual UI verification and hosted/app-dev/staging verification were not performed.
- No `params_keys.h` change, no `libparams_c.so` rebuild, and no changes to route speed, navd, or the small-screen mici UI.
