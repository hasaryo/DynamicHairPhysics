```text
Dynamic Hair Physics - SKSE Plugin
Copyright (C) 2026 hasaryo

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version, with the CommonLibSSE-NG Modding
Exception (see EXCEPTIONS.md).

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
GNU General Public License in LICENSE.txt for more details.

You should have received a copy of the GNU General Public License
along with this program. If not, see [https://www.gnu.org/licenses/](https://www.gnu.org/licenses/).
```

# Dynamic Hair Physics

Universal SKSE plugin (CommonLibSSE-NG) that adds native, real-time hair physics to static hair in Skyrim SE/AE/VR at runtime — with no offline patcher, no generated NIF/XML files, and no external physics engine dependencies.

## Features (Phase 1 — Scaffold & Runtime Inspection)
- Universal CommonLibSSE-NG build targeting SE (`1.5.97`), AE (`1.6.640`, `1.6.1170`, `1.7.104.0`), and VR (`1.4.15`).
- Runtime discovery of hair meshes, both `BSDynamicTriShape` and plain skinned `BSTriShape` (e.g. HG Hairdos), across FaceGen (`BSFaceGenNiNodeSkinned`), `BipedAnim`, and wig armors, while skipping existing SMP/HDT hairs, collision proxies, and non-hair parts.
- Live skeleton collision bone caching (`Head`, `Neck`, `Spine2`, `Spine1`, `L/R Clavicle`, `L/R UpperArm`, `L/R Forearm`) and live `kFace` head ellipsoid fitting.
- Clean `DynamicHelmetHair` interoperability contract (`HeadgearInterop`) with safe fallback for legacy builds.
- In-game SKSE Menu Framework (SMF) settings & live Phase 1 inspection panel.
- Two physics modes: "SMP like" (default) is the built-in solver. "AMD TressFX" finds strands along every lock of the same hair and moves them with TressFX physics on the graphics card. That mode works only while the mod StrandHair - TressFX Hair Engine is installed. `iTressFxStrands` (100 to 5000, default 1000) sets how many strands a hair gets at most.
- For mods that keep hair out of armor: `DynamicHairPhysics.dll` exports `bool DynamicHairPhysics_IsHandlingActor(RE::Actor*)`, which is true while the "AMD TressFX" mode keeps that actor's hair out of armor itself.

## Building

Requires [XMake](https://xmake.io) 3.0.0+, an MSVC C++23 toolchain and the Windows SDK (its `fxc.exe` compiles the shaders). Reuses CommonLibSSE-NG from `lib/commonlibsse-ng` or `../../HairHelmetFix/lib/commonlibsse-ng`.

```bat
xmake f -m release -o build/ng --skyrim_se=y --skyrim_ae=y --skyrim_vr=y -y
xmake build -y
```

## Phase 1 Inspection Log

With `bDebugLogging = true` in `DynamicHairPhysics.ini` (off by default; turn it on when reporting a bug), `DynamicHairPhysics.log` records:
- `DynamicHelmetHair` detection and SKSE interop handshake status.
- Player and nearby NPC hair shape discovery: vertex/triangle counts, `pureHead` vs `multiBone` skinning, weight source, head-space AABB, rough hang depth, hairline companion flags, and skip reasons.
- Live head ellipsoid fit and head-space positions of cached collision bones.

## License & Credits

Dynamic Hair Physics is licensed under the [GNU General Public License v3.0 or later](LICENSE.txt), with the CommonLibSSE-NG Modding Exception ([EXCEPTIONS.md](EXCEPTIONS.md)).

- **[SMP Hair Auto](https://github.com/traugdor/SMP-Hair-Auto)**, Copyright (C) 2026 traugdor, GPL-3.0-or-later. The hair segmentation and rigging logic in `src/HairAnalyzer.cpp` contains code and constants ported from SMP Hair Auto. Those portions remain under GPL-3.0-or-later. Dynamic Hair Physics is a separate SKSE plugin, not a version of SMP Hair Auto, and is not made or endorsed by its author. No SMP Hair Auto BodySlide collision assets are included.
- **[StrandHair - TressFX Hair Engine](https://github.com/hasaryo/StrandHair)**, Copyright (C) 2026 hasaryo, GPL-3.0-or-later. The "AMD TressFX" physics mode uses changed copies of its simulation and collision code (most of `src/strands`, `src/CharacterMesh.cpp` and `shaders`).
- **[AMD TressFX 4.1](https://github.com/GPUOpen-Effects/TressFX)**, Copyright (c) 2020 Advanced Micro Devices, Inc., MIT License. `shaders/tressfx` holds changed copies of its shaders, as StrandHair has them. This mod is not made or endorsed by AMD.
- **[CommonLibSSE-NG](https://github.com/alandtse/CommonLibSSE-NG)** by alandtse and contributors, MIT License. Statically linked.
- **SKSE Menu Framework** API header (`src/SKSEMenuFramework.h`), used only for the optional in-game menu. SKSE Menu Framework itself is not included.

See [NOTICE.txt](NOTICE.txt) for the full notice.
