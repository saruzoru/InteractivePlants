# Interactive Foliage

SKSE plugin for Skyrim SE/AE. Branches, boughs, leaf clusters, fern fronds, flower stalks, hanging vines, roots and
moss bend away from the player and from NPCs and swing back. Weapon swings, arrows, spell projectiles and shout
waves push them too. Optional: grass clumps lean away. It works on the meshes the game has loaded, from any
mod: no data file, no mesh edits, no shader patch. Settings in `SKSE/Plugins/InteractiveFoliage.ini` or, with SKSE
Menu Framework, in game (F1).

## Build

Requirements: Visual Studio 2022 (C++ desktop workload), CMake 3.25+, Ninja, vcpkg packages for the
`x64-windows-static-md` triplet: `spdlog`, `fmt`, `directxtk`, `directxmath`, `rapidcsv`.

1. Clone with submodules (OpenVR, for the Skyrim VR part) [CommonLibSSE-NG](https://github.com/alandtse/CommonLibSSE-NG) v16.7.0 into `extern/CommonLibSSE-NG`
   (or pass `-DIFOL_COMMONLIB_DIR=<path>`).
2. From a VS x64 developer prompt:

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows-static-md
cmake --build build --target InteractiveFoliage
```

Output: `build/InteractiveFoliage.dll`. Install layout:

```
SKSE/Plugins/InteractiveFoliage.dll
SKSE/Plugins/InteractiveFoliage.ini        (from InteractiveFoliage.ini)
```

## Source layout

- `src/Analysis.cpp`: cuts a plant model into pieces (trunk and thick limbs stay rigid) and finds each piece's pivot.
- `src/Alpha.cpp`: reads the opacity of a `.dds` so flat root and vine cards can be parted between their strands.
- `src/Pieces.cpp`: draws an awake piece as its own shape and hides those triangles in the original.
- `src/Foliage.cpp`: tracks plants and actors near the player and runs the spring simulation.
- `src/Projectiles.cpp`: reads the game's live projectiles (arrows, spells, shout waves) and where they went off.
- `src/Grass.cpp`: optional; leans grass clumps by rewriting their rows in the game's instance buffers.
- `src/Settings.cpp`, `src/Menu.cpp`: INI and the SKSE Menu Framework page.

## License

Copyright (C) 2026 Saruzoru

GPL-3.0-or-later. See [LICENSE](LICENSE). This program is distributed without any warranty.
Statically links CommonLibSSE-NG (GPL-3.0-or-later).
