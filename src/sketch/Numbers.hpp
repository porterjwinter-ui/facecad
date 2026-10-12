// Text to number and back, the same on every machine.
//
// strtod, atof, std::stod and printf all follow LC_NUMERIC, and a desktop
// application runs under the user's locale: in German, French, Spanish and
// most of the rest of the world that makes "10.5" read as 10 and 10.5 print
// as "10,5". A design saved like that cannot be opened again by anyone. These
// read and write with '.' whatever the locale says.
#pragma once
#include <charconv>
#include <cstddef>
#include <string>
#include <system_error>

namespace fc {

// The number at text[at...]. Returns how many characters it took, 0 if there
// is no number there. A leading sign is part of it.
inline std::size_t readNumber(const std::string& text, std::size_t at, double& out) {
  if (at >= text.size()) return 0;
  const char* b = text.data() + at;
  const char* e = text.data() + text.size();
  const char* p = b;
  if (*p == '+') ++p;
  if (p == e) return 0;
  const auto r = std::from_chars(p, e, out);
  if (r.ec != std::errc()) return 0;
  return std::size_t(r.ptr - b);
}

// The whole of `text` as a number (blanks around it allowed), or `otherwise`.
inline double numberOr(const std::string& text, double otherwise = 0) {
  std::size_t i = 0;
  while (i < text.size() && (text[i] == ' ' || text[i] == '\t' || text[i] == '\r' || text[i] == '\n')) ++i;
  double v = 0;
  return readNumber(text, i, v) ? v : otherwise;
}

// The shortest text that reads back as exactly this number.
inline std::string numberText(double v) {
  char buf[40];
  const auto r = std::to_chars(buf, buf + sizeof buf, v);
  return r.ec == std::errc() ? std::string(buf, r.ptr) : std::string("0");
}

}  // namespace fc
