# Third-party work in this repository

## planegcs (`third_party/planegcs`)

The planar geometric constraint solver from [FreeCAD](https://www.freecad.org)
(`src/Mod/Sketcher/App/planegcs`), (c) 2011 Konstantinos Poulios and the
FreeCAD authors, under the GNU Lesser General Public License, version 2.1 or
later - the text in [LICENSE](LICENSE). Each source file carries its own
notice. FreeCAD-specific includes are satisfied by the small headers in
`third_party/planegcs/shim` rather than by changing the solver. One change has
been made to the sources, marked `facecad:` where it is: `System::solve` in
`GCS.cpp` returns the worst status of the decoupled components.

It is built as a shared library of its own.

## IBM Plex (`src/app/fonts`)

IBM Plex Sans and IBM Plex Mono, (c) 2017 IBM Corp., under the SIL Open Font
License, version 1.1 - the text in
[src/app/fonts/OFL-IBM-Plex.txt](src/app/fonts/OFL-IBM-Plex.txt).

## whisper.cpp, a Whisper model and miniaudio (`third_party/whisper`)

[whisper.cpp](https://github.com/ggml-org/whisper.cpp) 1.9.6 with ggml, (c) the
ggml authors, under the MIT License - the text in
[third_party/whisper/LICENSE](third_party/whisper/LICENSE). Only what runs on
the processor is here. `model/ggml-base.en-q5_1.bin` is OpenAI's Whisper
`base.en`, MIT License, converted and quantised by the whisper.cpp project.

[miniaudio](https://miniaud.io) by David Reid, public domain or MIT-0; the text
is at the end of `miniaudio/miniaudio.h`.

## Linked at run time, not included here

- [OpenCASCADE Technology](https://dev.opencascade.org) - LGPL-2.1 with the
  Open CASCADE exception.
- [Qt 6](https://www.qt.io) - LGPL-3.0 (among other licences).
- [Eigen](https://eigen.tuxfamily.org) (MPL-2.0) and
  [Boost](https://www.boost.org) (Boost Software License) headers are used at
  build time.
