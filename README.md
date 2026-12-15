# AI Driver — by DamzMods

AML plugin project for GTA San Andreas Android.

## Targets
- GTA SA Android 2.00 (ARMv7 / `armeabi-v7a`)
- GTA SA Android 2.10 (ARM64 / `arm64-v8a`)

## Planned controls
- Floating in-game launcher and touch-friendly ImGui menu
- AI ON/OFF, speed limit (20–200 km/h, default 80), driving style
- Right-lane preference, saved configuration
- Cars and motorcycles

## Implementation status

This repository was initially empty. The first implementation milestone is the AML/ImGui application shell and a reproducible dual-ABI build workflow. It is **not yet a finished autonomous-driving mod**.

The driving system must be integrated against the exact mobile game ABI and validated in-game before it can safely control player input. The route planner is deliberately read-only until control timing and input APIs are verified. A first read-only road-navigation layer now queries the game's vehicle path graph, finds a nearby loaded road node, and requests a successor node for roaming. It does not yet steer the vehicle. Waypoint routing, traffic-light behavior, collision avoidance, safe overtaking, stuck recovery and motorcycle-specific handling remain pending. They must not be represented as complete until implemented and tested.

## Build

GitHub Actions checks out the AML Android plugin base project, overlays this repository's plugin sources, and builds both ABIs with Android NDK r27c. Downloadable libraries are published as workflow artifacts after a successful build.

## Installation

Copy the ABI-matching `.so` into the AML mods directory. Do not install an ARM64 library into a 32-bit game or vice versa.

Author: **DamzMods**
