# Interactive Foliage

SKSE plugin for Skyrim SE and AE. Requires Address Library for SKSE Plugins.

Branches, fern fronds, flowers, vines and moss bend when the player or an NPC brushes past.
Weapon swings, arrows, spells and shouts also move them. Grass movement is optional.

Change settings in `SKSE/Plugins/InteractiveFoliage.ini` or press F1 with SKSE Menu Framework installed.
Keep plant lighting is on by default. Supported plants keep their original lighting as they bend.
Set `bKeepPlantLighting=0` to turn it off.

Skyrim VR: built in, never run. Requires VR Address Library for SKSEVR. Please report VR issues.

## Build

Use Visual Studio 2022 with the C++ desktop workload, CMake 3.25+ and Ninja.
The `x64-windows-static-md` vcpkg packages are `spdlog`, `fmt`, `directxtk`, `directxmath`, `rapidcsv`.

1. Clone with submodules (OpenVR, for the Skyrim VR part) [CommonLibSSE-NG](https://github.com/alandtse/CommonLibSSE-NG) v16.7.0 into `extern/CommonLibSSE-NG`
   (or pass `-DIFOL_COMMONLIB_DIR=<path>`).
2. Run these commands from a VS x64 developer prompt.

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows-static-md
cmake --build build --target InteractiveFoliage -j 4
```

Install `build/InteractiveFoliage.dll` and the INI under the Data folder.

```
SKSE/Plugins/InteractiveFoliage.dll
SKSE/Plugins/InteractiveFoliage.ini        (from InteractiveFoliage.ini)
```

## Source layout

- `src/Analysis.cpp` cuts a plant model into pieces (trunk and thick limbs stay rigid) and finds each piece's pivot.
- `src/Alpha.cpp` reads the opacity of a `.dds` so flat root and vine cards can be parted between their strands.
- `src/Pieces.cpp` draws moving foliage and uses separate shapes for meshes that need them.
- `src/PlantLighting.h` moves vertices on the original plant shape to preserve its lighting.
- `src/Foliage.cpp` tracks plants and actors near the player and runs the spring simulation.
- `src/Projectiles.cpp` reads the game's live projectiles (arrows, spells, shout waves) and where they went off.
- `src/Grass.cpp` leans grass clumps by rewriting their rows in the game's instance buffers.
- `src/Settings.cpp`, `src/Menu.cpp` handle the INI and the SKSE Menu Framework page.

## License

Copyright (C) 2026 Saruzoru

GPL-3.0-or-later. See [LICENSE](LICENSE). This program is distributed without any warranty.
Statically links CommonLibSSE-NG (GPL-3.0-or-later).
