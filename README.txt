Dynamic Hair Physics (DynamicHairPhysics) - SKSE Plugin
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
along with this program. If not, see https://www.gnu.org/licenses/.

Portions of this program are derived from SMP Hair Auto,
Copyright (C) 2026 traugdor (GPL-3.0-or-later), and from AMD TressFX,
Copyright (c) 2020 Advanced Micro Devices, Inc. (MIT). See NOTICE.txt
for third-party credits.

================================================================================

# Dynamic Hair Physics

*** v1.0.0 - EXPERIMENTAL, EXPECT BUGS ***
Version 1.0.0 is an experimental early build. Tested with vanilla
hairstyles, KS Hairdo's and some HG Hairdos styles (most of the
others should work fine too). Expect some bugs and
visual glitches, and settings may change between updates. It uses no ESP and writes nothing to your save, so it can be
installed or removed at any time.

Universal SKSE plugin for Skyrim Special Edition (1.5.97), Anniversary Edition
(1.6.640, 1.6.1170, 1.7.104.0), and Skyrim VR (1.4.15) that adds real-time
physics to static (non-SMP) hair at runtime. No offline patcher, no generated
NIF/XML files and no HDT-SMP dependency.

## Features
- Runtime discovery of static hair on FaceGen heads, hair parts and wigs
  (hairs that already use HDT-SMP, or that StrandHair draws as TressFX strands,
  are skipped).
- Automatic strand analysis: bangs swing in front of the face, short/medium hair
  gets gentle shape-preserving motion, long hair and ponytails get full swing.
  Buzzcuts stay static.
- Built-in 120 Hz XPBD solver with gravity, inertia, damping and stiffness.
- Physics mode (menu, or sPhysicsMode in the INI): "SMP like" (default) is this
  mod's own solver. "AMD TressFX" finds strands along every lock of the same hair
  and moves them with TressFX physics on the graphics card, for the player and the
  8 nearest NPCs. The hair keeps its mesh and textures. This mode works only while
  the mod StrandHair - TressFX Hair Engine is installed. TressFX Strands (menu, or
  iTressFxStrands in the INI) sets how many strands a hair gets at most: more of
  them split it into finer wisps.
- Head and body collisions (head, neck, spine, clavicles, arms).
- Optional NPC & follower support with distance culling and an actor cap.
- Coordination with Dynamic Helmet Hair (1.4.0 included) for physics under open
  helmets/hoods.
- Optional live settings and inspection menu via SKSE Menu Framework.

## Installation
Install with Mod Organizer 2 or Vortex. The FOMOD installer lets you pick
who gets physics (player only, player + followers, or player + all NPCs)
and whether to use the SKSE Menu Framework menu or the INI only. Settings are in
Data\SKSE\Plugins\DynamicHairPhysics.ini. Logs are written to
Documents\My Games\Skyrim Special Edition\SKSE\DynamicHairPhysics.log.

## Requirements
- SKSE64 / SKSEVR matching your game version
- Address Library for SKSE Plugins (or VR Address Library)
- Optional: SKSE Menu Framework, Dynamic Helmet Hair
- For the "AMD TressFX" physics mode only: StrandHair - TressFX Hair Engine
  (any version)

## Building from Source

### Requirements
- XMake 3.0.0+ (https://xmake.io)
- Visual Studio 2022 / 2026 C++23 toolchain
- Windows SDK (its fxc.exe compiles the shaders)
- CommonLibSSE-NG (lib/commonlibsse-ng, or ../../HairHelmetFix/lib/commonlibsse-ng)

### Build Universal NG DLL (SE 1.5.97 / AE 1.6.640 / AE 1.6.1170 / AE 1.7.104.0 / VR 1.4.15)
```bat
xmake f -m release -o build/ng --skyrim_se=y --skyrim_ae=y --skyrim_vr=y -y
xmake build -y
```

### Offline tests
```bat
xmake build -y DynamicHairPhysicsTests
xmake run DynamicHairPhysicsTests
```
