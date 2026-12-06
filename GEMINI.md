# Dynamic SMP Hair — Build Instructions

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
  - Stages `DynamicSmpHair.dll` and `config/DynamicSmpHair.ini` into `final/SKSE/Plugins/`.
  - Copies `DynamicSmpHair.dll` (and `.pdb` if present, plus `.ini` if missing) to `F:\Facti\mods\DynamicSmpHair_Dev\SKSE\Plugins` when that directory exists.

## Unit Tests

- To build and run the offline unit tests (`DynamicSmpHairTests`, `set_default(false)` in `xmake.lua`):
```bat
xmake build -y DynamicSmpHairTests && xmake run DynamicSmpHairTests
```

## Packaging

- Package release archives from `final/` (containing `SKSE/`) as `.7z` (e.g. `DynamicSmpHair.7z`).
- Give test/uncommitted builds a `_Test` suffix before the extension (e.g. `DynamicSmpHair_Test.7z`). Only builds from committed/release code keep the plain name.
