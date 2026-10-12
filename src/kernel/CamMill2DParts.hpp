// What the 2D strategy files share among themselves: how a declaration is
// built, what every strategy works out before it starts, and how picks become
// geometry. Not for anything outside CamMill2D.cpp, CamPocket.cpp and
// CamDrill.cpp.
#pragma once

#include "CamMill2D.hpp"

#include <string>
#include <vector>

namespace fc::cam::m2d {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 2 * kPi;
inline constexpr double kDeg = kPi / 180.0;

inline bool no(std::string& why, const std::string& reason) {
  why = reason;
  return false;
}

// Builds a strategy's declaration a line at a time, on top of the shared
// settings it takes from the core.
struct Declare {
  StrategyDecl decl;
  ParamGroup group = ParamGroup::Passes;
  std::string section;
  Declare(const char* name, const char* label, unsigned shared) {
    decl.name = name;
    decl.label = label;
    decl.params = sharedParams(shared);
  }
  ParamDecl& add(const char* name, const char* label, ParamType type, const char* def, const char* when = "", const char* hint = "") {
    ParamDecl p;
    p.name = name; p.label = label; p.group = group; p.section = section; p.type = type;
    p.def = def; p.when = when; p.hint = hint;
    decl.params.push_back(p);
    return decl.params.back();
  }
  ParamDecl& choice(const char* name, const char* label, std::vector<std::string> choices, const char* def,
                    const char* when = "", const char* hint = "") {
    ParamDecl& p = add(name, label, ParamType::Choice, def, when, hint);
    p.choices = std::move(choices);
    return p;
  }
  ParamDecl& picks(const char* name, const char* label, const char* when = "", const char* hint = "") {
    return add(name, label, ParamType::Picks, "", when, hint);
  }
  // A shared setting given another starting value, or taken out where the
  // strategy has no use for it.
  void start(const char* name, const char* def) {
    for (ParamDecl& p : decl.params) if (p.name == name) p.def = def;
  }
  void without(std::initializer_list<const char*> names) {
    for (const char* name : names)
      for (std::size_t i = 0; i < decl.params.size(); ++i)
        if (decl.params[i].name == name) { decl.params.erase(decl.params.begin() + std::ptrdiff_t(i)); break; }
  }
  void at(ParamGroup g, const char* heading) { group = g; section = heading; }
};

// What every strategy here has worked out before it makes a pass.
struct Work {
  const GenerateInput* in = nullptr;
  const Values* v = nullptr;
  const Tool*   tool = nullptr;
  ToolOutline   outline;
  double radius = 0;               // of the cutter
  double tolerance = 0.01;
  HeightValues  h;
  LinkSettings  link;
  DepthSettings depths;
  CutDirection  direction = CutDirection::Climb;
  bool   materialRight = true;
  double radialStock = 0, axialStock = 0;
  std::vector<std::string> warnings;
};
// The tool, the heights and the link settings of an operation. `lowest` and
// `highest`: of the geometry it is to cut, which a bottom or a top "from
// selection" stands on when nothing was picked for the height itself.
bool begin(const GenerateInput& in, Work& w, const double* lowest, const double* highest, std::string& why);
// Passes linked, smoothed and slowed as the operation's settings ask.
bool finish(Work& w, std::vector<Pass> passes, Toolpath& out, std::string& why);
bool finish(Work& w, const std::vector<Stretch>& stretches, Toolpath& out, std::string& why);
// What the settings ask of a toolpath once it is linked: rapids as fast
// feeds, slowing at corners; and the warnings gathered on the way.
void polish(Work& w, Toolpath& path);

// An operation's picks for one setting, as contours.
bool pickedContours(const GenerateInput& in, const std::string& param, double tolerance, std::vector<Contour>& out, std::string& why);
bool pickedPlaces(const GenerateInput& in, const std::string& param, std::vector<gp_Pnt>& out, std::string& why);
bool hasPicks(const GenerateInput& in, const std::string& param);
// The lowest and highest points of contours.
void spanOfHeights(const std::vector<Contour>& c, double& lowest, double& highest);

// A flat area to machine: where the tool's edge may go, and between what
// heights.
struct Area {
  Region region;
  std::vector<int> openSpans;      // of its first loop
  double top = 0, floor = 0;
  bool   ownHeights = false;       // read off a pocket of the model
};
// Picks as areas: pockets as the model has them, anything else as the
// regions its closed contours make.
bool pickedAreas(const GenerateInput& in, const std::string& param, double tolerance, std::vector<Area>& out, std::string& why);
// The area the stock covers, seen down the tool: what was picked for it, or
// the setup's stock.
bool stockRegion(const GenerateInput& in, const std::string& param, double tolerance, Region& out, std::string& why);

Compensation compensationOf(const Values& v);
// The mark a pass carries for the control: the side of its path the tool is
// on, or nothing when the computer has done all of it.
int compensationMark(Compensation c, bool materialRight);
// The top and bottom of one feature: its own, where the height is "from
// selection" and nothing was picked for it; the operation's otherwise.
void featureHeights(const Work& w, const RoundFeature& f, double& top, double& bottom);
// The round features an operation's settings choose.
bool pickedRound(const GenerateInput& in, bool withBosses, std::vector<RoundFeature>& out, std::vector<Hole>* holesOut, std::string& why);
// The settings by which round features are chosen, added to a declaration.
void declareRound(Declare& d, bool withBosses, bool withPoints);

// A contour with every height below `z` raised to it.
Contour raisedTo(const Contour& c, double z);

// The strategies, and their declarations.
StrategyDecl faceDecl();
StrategyDecl outlineDecl();
StrategyDecl slotDecl();
StrategyDecl followDecl();
StrategyDecl carveDecl();
StrategyDecl edgeBreakDecl();
StrategyDecl pocketDecl();
StrategyDecl clearDecl();
StrategyDecl threadDecl();
StrategyDecl boreDecl();
StrategyDecl circleDecl();
StrategyDecl drillDecl();
bool faceStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool outlineStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool slotStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool followStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool carveStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool edgeBreakStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool pocketStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool clearStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool threadStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool boreStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool circleStrategy(const GenerateInput& in, Toolpath& out, std::string& why);
bool drillStrategy(const GenerateInput& in, Toolpath& out, std::string& why);

}  // namespace fc::cam::m2d
