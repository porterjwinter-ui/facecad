// Windows only. The build puts this in front of every source file there that
// uses OpenCASCADE (the top CMakeLists.txt, "-include"); nothing includes it
// by name, and on Linux and macOS it is never read.
//
// <windows.h> makes macros of ordinary words -- near, far, small, min, max --
// and OpenCASCADE's headers bring <windows.h> into nearly every file. The code
// uses those words as names: a near point and a far one, the small of two
// radii. So <windows.h> is read here, first and once, and the words are given
// back. When OpenCASCADE or Qt ask for it again further down it is already
// in, and changes nothing.
#pragma once
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX            // no min() and max() macros: std::min and std::max are meant
#endif
#include <windows.h>
#undef near
#undef far
#undef small
// NEAR and FAR are the Windows headers' own spellings: macros for "near" and
// "far", which have meant nothing since Windows 3. They go on meaning nothing
// for any Windows header that is read after this.
#undef NEAR
#undef FAR
#define NEAR
#define FAR
#endif
