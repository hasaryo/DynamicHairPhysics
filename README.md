# Dynamic Hair Physics

Universal SKSE plugin (CommonLibSSE-NG) that adds native, real-time hair physics to static hair in Skyrim SE/AE/VR at runtime — with no offline patcher, no generated NIF/XML files, and no external physics engine dependencies.

## Features (Phase 1 — Scaffold & Runtime Inspection)
- Universal CommonLibSSE-NG build targeting SE (`1.5.97`), AE (`1.6.640`, `1.6.1170`, `1.7.104.0`), and VR (`1.4.15`).
- Runtime discovery of `BSDynamicTriShape` hair meshes across FaceGen (`BSFaceGenNiNodeSkinned`), `BipedAnim`, and wig armors, while skipping existing SMP/HDT hairs, collision proxies, and non-hair parts.
- Live skeleton collision bone caching (`Head`, `Neck`, `Spine2`, `Spine1`, `L/R Clavicle`, `L/R UpperArm`, `L/R Forearm`) and live `kFace` head ellipsoid fitting.
- Clean `DynamicHelmetHair` interoperability contract (`HeadgearInterop`) with safe fallback for legacy builds.
- In-game SKSE Menu Framework (SMF) settings & live Phase 1 inspection panel.

## Building

Requires [XMake](https://xmake.io) 3.0.0+ and an MSVC C++23 toolchain. Reuses CommonLibSSE-NG from `lib/commonlibsse-ng` or `../../HairHelmetFix/lib/commonlibsse-ng`.

```bat
xmake f -m release -o build/ng --skyrim_se=y --skyrim_ae=y --skyrim_vr=y -y
xmake build -y
```

## Phase 1 Inspection Log

With `bDebugLogging = true` in `DynamicHairPhysics.ini` (off by default; turn it on when reporting a bug), `DynamicHairPhysics.log` records:
- `DynamicHelmetHair` detection and SKSE interop handshake status.
- Player and nearby NPC hair shape discovery: vertex/triangle counts, `pureHead` vs `multiBone` skinning, weight source, head-space AABB, rough hang depth, hairline companion flags, and skip reasons.
- Live head ellipsoid fit and head-space positions of cached collision bones.
