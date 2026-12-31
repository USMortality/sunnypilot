# Destination place-search UI evidence

Captured locally with a headless raylib fixture for the mici on-road destination dialog. The fixture stubs the
submaster/params plumbing and supplies five deterministic search results; no network or device services were used.

Tested commit: `7f731c705e4af3661b8d4567fb7f5cbca63427a1`

## Search card and privacy note

Tested commit: `7f731c705e4af3661b8d4567fb7f5cbca63427a1`
Route: mici on-road destination dialog (NavDestinationDialog, opened from the navigation panel's destination button)
Viewport: 536x240
State: initial search card, above latitude/longitude, with the one-line online/privacy note

![Search card at 536x240](destination-search-card-536x240.png)

## Populated result list

Tested commit: `7f731c705e4af3661b8d4567fb7f5cbca63427a1`
Route: mici on-road destination dialog (NavDestinationDialog, opened from the navigation panel's destination button)
Viewport: 536x240
State: first result card after submitting "Karlsruhe Hbf", showing place name, short address and distance from the car

![Result card at 536x240](destination-search-results-536x240.png)

Tested commit: `7f731c705e4af3661b8d4567fb7f5cbca63427a1`
Route: mici on-road destination dialog (NavDestinationDialog, opened from the navigation panel's destination button)
Viewport: 1440x900
State: populated result list with multiple place cards under the search card

![Result list at 1440x900](destination-search-results-1440x900.png)

## Destination set

Tested commit: `7f731c705e4af3661b8d4567fb7f5cbca63427a1`
Route: mici on-road destination dialog (NavDestinationDialog, opened from the navigation panel's destination button)
Viewport: 1440x900
State: after tapping the first result, latitude and longitude cards are filled from that result

![Coordinates filled after selecting a result](destination-search-set-coordinates-1440x900.png)

Tested commit: `7f731c705e4af3661b8d4567fb7f5cbca63427a1`
Route: mici on-road destination dialog (NavDestinationDialog, opened from the navigation panel's destination button)
Viewport: 536x240
State: route status shows "destination set — requesting route" after selecting a result

![Destination set status](destination-search-set-status-536x240.png)

## Validation

Commands run and results:

- `PYTHONPATH=opendbc_repo python3 -m pytest openpilot/selfdrive/navigation/tests/test_geocode.py openpilot/selfdrive/navigation/tests/test_destination.py openpilot/selfdrive/navigation/tests/test_route_status.py openpilot/selfdrive/ui/mici/tests/test_destination_search.py openpilot/selfdrive/ui/mici/tests/test_destination_dialog.py -q` → **34 passed**
- `python3 -m ruff check openpilot/selfdrive/navigation/geocode.py openpilot/selfdrive/navigation/destination_search.py openpilot/selfdrive/navigation/tests/test_geocode.py openpilot/selfdrive/ui/mici/onroad/destination_dialog.py openpilot/selfdrive/ui/mici/tests/test_destination_search.py openpilot/selfdrive/ui/mici/tests/test_destination_dialog.py openpilot/system/ui/lib/application.py` → **All checks passed**
- `git diff --check` → **clean**

Steps skipped:

- Full repository test/build suite was not run, per job constraints.
- `test_navigation.py`, `test_route_speed_controller.py`, and the params-backed `test_route_profile.py` controller cases could not be collected on this host because the repository's prebuilt `openpilot/common/libparams_c.so` is device-architecture and fails to load; the existing destination and route-status navigation tests ran and passed.
- Live Mapbox and Nominatim calls were not made; provider behavior is covered with the fake fetch in `test_geocode.py`.
- Physical-device/manual UI verification and hosted/app-dev/staging verification were not performed. Dialog behavior was exercised with the local headless raylib fixture only.

