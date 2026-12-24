# facecad

[![build](https://github.com/porterjwinter-ui/facecad/actions/workflows/build.yml/badge.svg)](https://github.com/porterjwinter-ui/facecad/actions/workflows/build.yml)

A parametric, history-based 3D CAD modeller for mechanical parts, written in
C++ on the [OpenCASCADE](https://dev.opencascade.org) geometry kernel and Qt 6.

You draw 2D sketches on planes or flat faces, constrain and dimension them,
turn them into solids (extrude, revolve, sweep, loft ...) and refine those
(round, bevel, hollow, hole, thread, pattern ...). Every step is a feature in a
timeline: any of them can be reopened and changed, and everything after it
rebuilds. Every number can be an expression over named parameters and other
dimensions.

What is in it:

- a constraint sketcher (lines, arcs, circles, ellipses, splines, slots, text;
  geometric constraints and driving or reference dimensions; a diagnosis of
  what is still free and what conflicts) on FreeCAD's `planegcs` solver;
- solid, surface and subdivision ("form") modelling, with names for faces and
  edges that survive rebuilds, so later features keep hold of what they were
  made on;
- a timeline with rollback, suppress, reorder and edit; parameters; undo;
- an AI column that works on the design with the app's own commands: through
  Claude Code, Codex or another agent installed on the computer, or an API key;
  speech is written down on the computer itself ([docs/AI.md](docs/AI.md));
- plugins: programs in any language that change the design
  ([docs/PLUGINS.md](docs/PLUGINS.md));
- STEP, IGES, BREP and STL in; STEP and STL out; DXF and SVG for sketches;
- kernel modules that the interface is still being built on: triangle meshes
  (repair, reduce, remesh, cut; STL, OBJ, PLY, 3MF, GLB and USD files),
  2D drawings by hidden-line removal (views, dimensions, SVG and DXF),
  parts and joints, standard metric fasteners, and the core of a machining
  (CAM) side: tools, setups, operations and tool paths.

It is under heavy development. The file format is not yet stable.

## Building

You need a C++23 compiler, CMake 3.24 or newer, Ninja, OpenCASCADE 7.8 or 7.9
(8 is not supported yet), Qt 6.5 or newer (Base and Declarative), Eigen 3 and
the Boost headers.

The commands below are the ones CI runs: the build workflow of this repository
runs them, character for character, on each platform at every push. The badge
above says whether they pass. The last line of each runs the tests.

### Linux (any distribution)

With [micromamba](https://mamba.readthedocs.io/en/latest/installation/micromamba-installation.html)
(or `conda` / `mamba`, same arguments):

```bash
micromamba create -y -n facecad -c conda-forge cxx-compiler cmake ninja occt=7.9 qt6-main eigen libboost-headers libgl-devel libegl-devel
micromamba run -n facecad cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DFACECAD_BUILD_PYTHON=OFF
micromamba run -n facecad cmake --build build
micromamba run -n facecad ctest --test-dir build --output-on-failure -E "ui|python|stress|review|thread"
```

The program is then `build/src/app/facecad`.

### Linux, with Fedora's own packages

```bash
sudo dnf install -y gcc-c++ cmake ninja-build opencascade-devel qt6-qtbase-devel qt6-qtdeclarative-devel eigen3-devel boost-devel
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DFACECAD_BUILD_PYTHON=OFF
cmake --build build
ctest --test-dir build --output-on-failure -E "ui|python|stress|review|thread"
```

CI does this on the current Fedora release. (Distributions that ship an
OpenCASCADE older than 7.8 - Ubuntu 24.04 and Debian 12 among them - or one
newer than 7.9 need the micromamba recipe above.)

### macOS

With micromamba, as on Linux:

```bash
micromamba create -y -n facecad -c conda-forge cxx-compiler cmake ninja occt=7.9 qt6-main eigen libboost-headers
micromamba run -n facecad cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DFACECAD_BUILD_PYTHON=OFF
micromamba run -n facecad cmake --build build
micromamba run -n facecad ctest --test-dir build --output-on-failure -E "ui|python|stress|review|thread"
```

The app is then `build/src/app/facecad.app`: open it from the Finder, or with
`open build/src/app/facecad.app`. It uses the libraries of the micromamba
environment, so keep that.

### Windows

In an [MSYS2](https://www.msys2.org) **CLANG64** shell:

```bash
pacman -S --needed --noconfirm mingw-w64-clang-x86_64-clang mingw-w64-clang-x86_64-cmake mingw-w64-clang-x86_64-ninja mingw-w64-clang-x86_64-opencascade mingw-w64-clang-x86_64-qt6-base mingw-w64-clang-x86_64-qt6-declarative mingw-w64-clang-x86_64-eigen3 mingw-w64-clang-x86_64-boost
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DFACECAD_BUILD_PYTHON=OFF
cmake --build build
ctest --test-dir build --output-on-failure -E "ui|python|stress|review|thread"
```

The program is then `build/bin/facecad.exe`; run it from the CLANG64 shell, or
with `C:\msys64\clang64\bin` on the `PATH`.

(Not UCRT64 for now. It builds there too, but MSYS2's UCRT64 package of
OpenCASCADE 7.9.3 crashes when asked whether a point is inside a solid, and
four of the tests crash with it.)

## The tests

The test line leaves out the long ones (`stress`, `review` and `thread` take
minutes each; drop their names from `-E` to run them) and the end-to-end test
of the interface (`ui`). That one drives the real window on a private X
display and so runs on Linux only:
`gate/headless.sh build/src/app/facecad --selftest`.

On macOS and Windows a feature that overruns the kernel's time limit is asked
to stop, as on Linux, but is not forced to: see `src/kernel/Document.cpp`.

## Layout

    src/sketch/    the sketch: entities, constraints, solving, diagnosis
    src/kernel/    names for faces and edges, features, the document and its
                   timeline, file formats, meshes, drawings, parts, machining
    src/app/       the Qt application
    src/python/    a small Python module over the kernel (optional)
    third_party/   planegcs, the constraint solver from FreeCAD; whisper.cpp, speech to text
    tests/         one program per area; `ctest` runs them
    gate/          the experiments the design decisions were taken from

## Licence

facecad is free software: you may redistribute and modify it under the terms
of the GNU Lesser General Public License, version 2.1 or (at your option) any
later version. See [LICENSE](LICENSE). It comes with no warranty.

`third_party/planegcs` is from [FreeCAD](https://www.freecad.org) (LGPL-2.1 or
later, (c) the FreeCAD authors); the fonts in `src/app/fonts` are IBM Plex
(SIL Open Font License 1.1); `third_party/whisper` is whisper.cpp with a
Whisper model (MIT) and miniaudio (public domain or MIT-0). See [THIRD-PARTY.md](THIRD-PARTY.md).
