# AI Driver — by DamzMods

AML plugin project for GTA San Andreas Android.

## Targets
- GTA SA Android 2.00 (ARMv7 / armeabi-v7a)
- GTA SA Android 2.10 (ARM64 / arm64-v8a)

## Menu
- Floating launcher and ImGui settings menu
- AI ON/OFF, speed limit (20–200 km/h), driving style
- Right-lane preference toggle (approximate road-width-based offset)
- Settings saved to `AI-Driver.ini`

## Current navigation beta

- Requires a map waypoint and the player must be in the driver seat.
- Reads the active map waypoint from GTA's radar traces.
- Requests the road-path sectors along the current-position-to-waypoint corridor, waits until they are loaded, then requests a route through GTA's vehicle road graph and steers toward successive road nodes.
- If no road route is available, direct steering is allowed only for the final 35 metres; otherwise the controller waits instead of driving blindly across the map.
- Stops near the waypoint (10 metre arrival radius).
- AI is OFF by default.
- When AI is disabled, the waypoint is missing, or the player no longer drives the vehicle, the plugin releases its direct gas, brake and steering commands and releases its requested path sectors.
- Basic forward-corridor detection stops behind vehicles, pedestrians and world objects; it waits for the corridor to clear rather than attempting risky overtaking.
- Detects GTA traffic-light models and uses the game’s current signal phase to stop at red and at yellow when stopping distance permits.
- Applies gentler steering and a 32 km/h test cap to bikes and BMX.
- If the vehicle is commanded to move but makes no progress for 6 seconds without a detected obstacle or red/yellow light, the plugin clears the stale road node and recalculates the route.
- Temporary test speed cap: 40 km/h. Style caps are 25 km/h (Santai), 32 km/h (Normal), and 40 km/h (Agresif).

## Not implemented / not verified

This is not yet a complete autonomous driving system. Steering around obstacles and safe overtaking are not implemented. Traffic-light stopping is basic and has not been verified in-game. Stuck recovery currently means recalculating the road route after 6 seconds without progress; it does not perform a reverse manoeuvre. Bike/BMX support is basic, without advanced balancing. Right-lane preference is a small approximate offset from the road path, not full lane-graph selection. Runtime behavior and road-node ordering must still be verified in GTA SA Android on a real device. A successful native build only confirms compilation and packaging; it does not prove in-game driving works.

## Build and installation

GitHub Actions builds ARMv7 and ARM64 libraries with Android NDK r27c. Download the latest successful `AI-Driver-Android` artifact, extract it, and install only the library matching the game's ABI:
- GTA SA Android 2.10 64-bit: `AI-Driver-arm64-v8a.so`
- GTA SA Android 2.00 32-bit: `AI-Driver-armeabi-v7a.so`

Author: **DamzMods**
