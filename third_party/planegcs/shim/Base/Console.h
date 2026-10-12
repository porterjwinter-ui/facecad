// Shim for FreeCAD's Base::Console. planegcs uses it only for diagnostics.
//
// Messages route to a sink the host installs and default to silence: the
// solver is being lifted as a NUMERICAL library, and its own diagnosis layer
// is deliberately not adopted (diagnose() takes the solver algorithm as a
// parameter, so the answer to "is this sketch well-constrained?" depends on
// which line search ran -- FreeCAD #5861, closed as not planned).
#pragma once

#include <format>
#include <functional>
#include <string>
#include <utility>

namespace Base {

class ConsoleSingleton {
public:
  using Sink = std::function<void(const char* level, const std::string&)>;
  static ConsoleSingleton& instance() { static ConsoleSingleton c; return c; }
  void setSink(Sink s) { mySink = std::move(s); }

  // fmt-style (current FreeCAD)
  template <class... A> void log    (std::format_string<A...> f, A&&... a) { emit_("log",  f, std::forward<A>(a)...); }
  template <class... A> void message(std::format_string<A...> f, A&&... a) { emit_("msg",  f, std::forward<A>(a)...); }
  template <class... A> void warning(std::format_string<A...> f, A&&... a) { emit_("warn", f, std::forward<A>(a)...); }
  template <class... A> void error  (std::format_string<A...> f, A&&... a) { emit_("err",  f, std::forward<A>(a)...); }
  template <class... A> void developerWarning(const void*, std::format_string<A...> f, A&&... a) { emit_("warn", f, std::forward<A>(a)...); }
  template <class... A> void developerError  (const void*, std::format_string<A...> f, A&&... a) { emit_("err",  f, std::forward<A>(a)...); }

  // printf-style (older call sites)
  void Log(const char* s, ...)     { raw_("log",  s); }
  void Message(const char* s, ...) { raw_("msg",  s); }
  void Warning(const char* s, ...) { raw_("warn", s); }
  void Error(const char* s, ...)   { raw_("err",  s); }

private:
  template <class... A>
  void emit_(const char* lvl, std::format_string<A...> f, A&&... a) {
    if (mySink) mySink(lvl, std::format(f, std::forward<A>(a)...));
  }
  void raw_(const char* lvl, const char* s) { if (mySink) mySink(lvl, s ? s : ""); }
  Sink mySink;
};

inline ConsoleSingleton& Console() { return ConsoleSingleton::instance(); }

}  // namespace Base
