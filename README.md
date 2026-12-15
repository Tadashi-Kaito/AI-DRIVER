# AI Driver — by DamzMods

AML plugin project for GTA San Andreas Android.

## Targets
- GTA SA Android 2.00 (ARMv7 / armeabi-v7a)
- GTA SA Android 2.10 (ARM64 / arm64-v8a)

## Menu
- Floating launcher and ImGui settings menu
- AI ON/OFF, speed limit (20–200 km/h), driving style
- Right-lane preference and saved configuration

## Current test build

The plugin now has an **experimental low-speed road-following controller**:
- Finds a nearby loaded vehicle-road node and requests wandering successor nodes.
- Uses the player vehicle's forward direction to calculate steering toward the current road target.
- Applies accelerator/brake and steering only when the player is the vehicle's driver.
- AI is OFF by default after startup; enable it manually in the menu.
- Temporary test speed cap: 40 km/h (style caps are lower for Relaxed and Normal).

**Important limitations:** this is an early road-following test, not a complete self-driving system. It does not yet detect or avoid traffic, pedestrians or obstacles; obey traffic lights; follow map waypoints; safely overtake; recover from a jam; or provide validated motorcycle handling. Test only on a clear, open road, at low speed, and turn AI OFF immediately if steering behaves unexpectedly. Game testing is still required to verify input timing and handling on both Android ABIs.

## Build

GitHub Actions builds both ABIs with Android NDK r27c. Successful builds publish downloadable .so libraries as workflow artifacts.

## Installation

Download the artifact for the current successful workflow run, extract it, and install only the matching ABI library into AML mods. Never install ARM64 into a 32-bit game or ARMv7 into a 64-bit game.

Author: **DamzMods**
