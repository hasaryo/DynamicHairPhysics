- For everyday release rebuilds, run only `xmake -y` (incremental, a few seconds).
- Run `xmake f -m release -o build/ng --skyrim_se=y --skyrim_ae=y --skyrim_vr=y && xmake -y` only on a clean checkout or when build options change; reconfiguring triggers a full rebuild including CommonLibSSE-NG (several minutes).
- `xmake.lua`'s `after_build` hook automatically stages `DynamicHairPhysics.dll` and `DynamicHairPhysics.ini` into `final/SKSE/Plugins/` and copies the DLL/PDB (and INI if missing) to `F:\Facti\mods\DynamicHairPhysics_Dev\SKSE\Plugins` when present.
- To build and run offline tests: `xmake build -y DynamicHairPhysicsTests && xmake run DynamicHairPhysicsTests`.
- Release `.7z` is a FOMOD installer (`fomod/` holds info.xml + ModuleConfig.xml; `after_build` stages `00 Core` + six INI presets in `build/pkg_fomod`). Release archives in `final/` follow the Dynamic Helmet Hair naming: `Dynamic Hair Physics v<version>.7z` plus `Dynamic Hair Physics v<version> - Source.zip`; builds from uncommitted/test changes get a `_Test` suffix (e.g. `Dynamic Hair Physics v1.0.0_Test.7z`). `after_build` generates these names from `set_version`.

## DHH Compatibility Goals

DSH must work alongside **stock Dynamic Helmet Hair (DHH) 1.3.4**, with no changes to DHH and no interop handshake ("companion mode").
- **No helmet:** DSH owns the hair and runs physics.
- **Helmet on:** DHH fits the hair under the helmet. DSH keeps physics running on top of DHH's fit: pins hold DHH's shape, loose strands still move. Never move DHH's sentinel vertices (they must stay within sqrt(0.001) of DHH's write, or DHH re-applies its fit every frame and the hair flickers).
- **Helmet removed:** physics come back right away, with no deformed leftover fit.
- **No hand-off loops:** the game's per-frame reset to the original pose is not a foreign write. Keep the loop breaker (tolerated writes) so DSH and DHH never fight over the buffer.
- **Collisions:** hair must not clip into the body, armor, or neck, whether standing, walking, or naked; this includes stiff, spine-weighted strands. Collision pushes never apply to DHH-fitted vertices.
- **Known open issue:** loading a save with a helmet on can make DSH treat DHH's fit as the hair's rest pose ("0 placed by DHH" in the log).