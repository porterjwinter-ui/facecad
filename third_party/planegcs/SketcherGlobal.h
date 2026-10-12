// Shim for FreeCAD's SketcherGlobal.h, which only defines the DLL
// import/export decoration. planegcs sources are vendored unmodified, and
// they include it by relative path, so the directory depth below mirrors
// FreeCAD's (App/planegcs/) rather than the sources being patched.
#pragma once
#define SketcherExport
