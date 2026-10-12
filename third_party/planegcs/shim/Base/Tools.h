// Shim for FreeCAD's Base/Tools.h. planegcs uses only Base::Tools::toStdString
// style helpers and the timing wrapper; neither is load-bearing for solving.
#pragma once
#include <string>
#include <sstream>

namespace Base {
struct Tools {
  template <class T> static std::string toStdString(const T& v) {
    std::ostringstream o; o << v; return o.str();
  }
};
}  // namespace Base
