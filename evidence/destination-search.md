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
