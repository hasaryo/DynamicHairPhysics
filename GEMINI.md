# Dynamic Hair Physics — Build Instructions

Build a single universal CommonLibSSE-NG DLL (`--skyrim_se=y --skyrim_ae=y --skyrim_vr=y`) in `build/ng` so `commonlibsse-ng.lib` stays cached for ~3–5s incremental rebuilds.

## Release Build (Universal NG: SE 1.5.97 / AE 1.6.640 / AE 1.6.1170 / AE 1.7.104.0 / VR 1.4.15)

- For everyday release rebuilds, run only `xmake -y` (incremental, a few seconds):
```bat
xmake -y
```
- Run the full configure + build only on a clean checkout or when build options change. Reconfiguring triggers a full rebuild including CommonLibSSE-NG (several minutes):
```bat
xmake f -m release -o build/ng --skyrim_se=y --skyrim_ae=y --skyrim_vr=y && xmake -y
```
- The `after_build` hook in `xmake.lua` automatically:
  - Stages `DynamicHairPhysics.dll` and `config/DynamicHairPhysics.ini` into `final/SKSE/Plugins/`.
  - Copies `DynamicHairPhysics.dll` (and `.pdb` if present, plus `.ini` if missing) to `F:\Facti\mods\DynamicHairPhysics_Dev\SKSE\Plugins` when that directory exists.

## Unit Tests

- To build and run the offline unit tests (`DynamicHairPhysicsTests`, `set_default(false)` in `xmake.lua`):
```bat
xmake build -y DynamicHairPhysicsTests && xmake run DynamicHairPhysicsTests
```

## Packaging

- Package release archives from `final/` (containing `SKSE/`) as `.7z` (e.g. `DynamicHairPhysics.7z`).
- Give test/uncommitted builds a `_Test` suffix before the extension (e.g. `DynamicHairPhysics_Test.7z`). Only builds from committed/release code keep the plain name.

## DHH Compatibility Goals

DSH must work alongside **stock Dynamic Helmet Hair (DHH) 1.3.4**, with no changes to DHH and no interop handshake ("companion mode").
- **No helmet:** DSH owns the hair and runs physics.
- **Helmet on:** DHH fits the hair under the helmet. DSH keeps physics running on top of DHH's fit: pins hold DHH's shape, loose strands still move. Never move DHH's sentinel vertices (they must stay within sqrt(0.001) of DHH's write, or DHH re-applies its fit every frame and the hair flickers).
- **Helmet removed:** physics come back right away, with no deformed leftover fit.
- **No hand-off loops:** the game's per-frame reset to the original pose is not a foreign write. Keep the loop breaker (tolerated writes) so DSH and DHH never fight over the buffer.
- **Collisions:** hair must not clip into the body, armor, or neck, whether standing, walking, or naked; this includes stiff, spine-weighted strands. Collision pushes never apply to DHH-fitted vertices.
- **Known open issue:** loading a save with a helmet on can make DSH treat DHH's fit as the hair's rest pose ("0 placed by DHH" in the log).
