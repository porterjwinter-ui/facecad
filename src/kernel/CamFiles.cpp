// Machines, and the text a job, a machine, a template and a person's
// defaults are saved as.
//
// Kinds and choices that are C++ enums are written as their numbers, so a
// new value of any of them is to be added at its END: a file holds the
// numbers they had when it was saved.

#include "Cam.hpp"
#include "CamText.hpp"

#include <gp_Ax1.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <charconv>
#include <cmath>

namespace fc::cam {

// ------------------------------------------------------------------ machines

namespace {

bool isAxis(const MachineItem& i) { return i.kind == MachineItem::Kind::LinearAxis || i.kind == MachineItem::Kind::RotaryAxis; }

// The axes between the floor and the first item of one of two kinds, the one
// nearest the floor first.
std::vector<int> chainTo(const Machine& m, MachineItem::Kind a, MachineItem::Kind b) {
  std::vector<int> chain;
  int at = -1;
  // The first listed: a machine's items are in the order whoever described
  // it put them in, which is theirs to choose and stays as saved.
  for (std::size_t i = 0; i < m.items.size() && at < 0; ++i)
    if (m.items[i].kind == a || m.items[i].kind == b) at = int(i);
  // Up through the parents, which machineProblem has seen come before their
  // children; the count guards a ring in a machine nobody checked.
  for (std::size_t guard = 0; at >= 0 && at < int(m.items.size()) && guard <= m.items.size(); ++guard) {
    if (isAxis(m.items[std::size_t(at)])) chain.push_back(at);
    at = m.items[std::size_t(at)].parent;
  }
  std::reverse(chain.begin(), chain.end());
  return chain;
}

gp_Trsf chainPlacement(const Machine& m, const std::vector<int>& chain, const std::map<char, double>& at) {
  gp_Trsf all;
  for (int index : chain) {
    const MachineItem& axis = m.items[std::size_t(index)];
    const auto given = at.find(axis.coordinate);
    const double value = given != at.end() ? given->second : axis.home;
    gp_Vec dir(axis.dx, axis.dy, axis.dz);
    if (dir.Magnitude() < 1e-12) continue;
    dir.Normalize();
    gp_Trsf one;
    if (axis.kind == MachineItem::Kind::LinearAxis) one.SetTranslation(dir * value);
    else one.SetRotation(gp_Ax1(gp_Pnt(axis.ox, axis.oy, axis.oz), gp_Dir(dir)), value * 3.14159265358979323846 / 180.0);
    // Each axis rides on the ones before it.
    all.Multiply(one);
  }
  return all;
}

}  // namespace

std::string machineProblem(const Machine& m) {
  bool tool = false, work = false;
  std::string used;
  for (std::size_t i = 0; i < m.items.size(); ++i) {
    const MachineItem& it = m.items[i];
    if (it.parent >= int(i) || it.parent < -1) return "An item rides on one that comes after it";
    if (it.kind == MachineItem::Kind::Head || it.kind == MachineItem::Kind::Turret) tool = true;
    if (it.kind == MachineItem::Kind::Table || it.kind == MachineItem::Kind::MainSpindle || it.kind == MachineItem::Kind::SubSpindle) work = true;
    if (!isAxis(it)) continue;
    const bool linear = it.kind == MachineItem::Kind::LinearAxis;
    const std::string letters = linear ? "XYZ" : "ABC";
    if (letters.find(it.coordinate) == std::string::npos) return linear ? "A linear axis must be X, Y or Z" : "A rotary axis must be A, B or C";
    if (used.find(it.coordinate) != std::string::npos) return std::string("Two axes are both ") + it.coordinate;
    used += it.coordinate;
    if (std::hypot(it.dx, std::hypot(it.dy, it.dz)) < 1e-12) return std::string("Axis ") + it.coordinate + " has no direction";
    if (it.limited && it.most < it.least) return std::string("Axis ") + it.coordinate + " ends before it starts";
  }
  if (!tool) return "No head or turret";
  if (!work) return "No table or spindle";
  return "";
}

std::vector<int> toolChain(const Machine& m) { return chainTo(m, MachineItem::Kind::Head, MachineItem::Kind::Turret); }
std::vector<int> workChain(const Machine& m) {
  std::vector<int> chain = chainTo(m, MachineItem::Kind::Table, MachineItem::Kind::MainSpindle);
  return chain;
}

gp_Trsf toolPlacement(const Machine& m, const std::map<char, double>& at) {
  // Where the tool is on the floor, seen from where the work is on the floor.
  gp_Trsf work = chainPlacement(m, workChain(m), at);
  work.Invert();
  work.Multiply(chainPlacement(m, toolChain(m), at));
  return work;
}

char beyondTravel(const Machine& m, const std::map<char, double>& at) {
  for (const MachineItem& it : m.items) {
    if (!isAxis(it) || !it.limited) continue;
    const auto given = at.find(it.coordinate);
    const double value = given != at.end() ? given->second : it.home;
    if (value < it.least - 1e-9 || value > it.most + 1e-9) return it.coordinate;
  }
  return 0;
}

double rapidOf(const Machine& m) {
  double slowest = 0;
  for (const MachineItem& it : m.items)
    if (it.kind == MachineItem::Kind::LinearAxis && it.rapidFeed > 0)
      slowest = slowest > 0 ? std::min(slowest, it.rapidFeed) : it.rapidFeed;
  return slowest;
}

// ---------------------------------------------------------------------- text

namespace {

using text::Block;

std::string wholeText(std::uint64_t v) {
  char buf[24];
  const auto r = std::to_chars(buf, buf + sizeof buf, v);
  return std::string(buf, r.ptr);
}
std::uint64_t wholeOf(const std::string& s) {
  std::uint64_t v = 0;
  std::from_chars(s.data(), s.data() + s.size(), v);
  return v;
}
std::vector<double> asNumbers(const std::vector<int>& v) { return std::vector<double>(v.begin(), v.end()); }
std::vector<double> asNumbers(const std::vector<FeatureId>& v) { return std::vector<double>(v.begin(), v.end()); }
template <class T>
std::vector<T> fromNumbers(const std::vector<double>& v) {
  std::vector<T> out;
  for (double d : v) out.push_back(T(d));
  return out;
}
template <class E>
E enumOf(const Block& b, const char* key, E last, E otherwise) {
  const int v = b.whole(key, int(otherwise));
  return v >= 0 && v <= int(last) ? E(v) : otherwise;
}

void putAxis(Block& b, const AxisRef& a) {
  b.set("from", int(a.from));
  b.set("key", encodeKeys({a.key}));
  b.set("dir", std::vector<double>{a.x, a.y, a.z});
  b.set("flip", a.flip);
}
void getAxis(const Block* b, AxisRef& a) {
  if (!b) return;
  a.from = enumOf(*b, "from", AxisRef::From::Typed, AxisRef::From::ModelZ);
  const std::vector<ElementKey> keys = text::keysOf(*b, "key");
  if (!keys.empty()) a.key = keys.front();
  const std::vector<double> d = b->nums("dir");
  if (d.size() == 3) { a.x = d[0]; a.y = d[1]; a.z = d[2]; }
  a.flip = b->flag("flip");
}
void putPoint(Block& b, const PointRef& p) {
  b.set("from", int(p.from));
  b.set("key", encodeKeys({p.key}));
  b.set("box", std::vector<double>{double(int(p.bx)), double(int(p.by)), double(int(p.bz))});
  b.set("at", std::vector<double>{p.x, p.y, p.z});
}
void getPoint(const Block* b, PointRef& p) {
  if (!b) return;
  p.from = enumOf(*b, "from", PointRef::From::Typed, PointRef::From::ModelOrigin);
  const std::vector<ElementKey> keys = text::keysOf(*b, "key");
  if (!keys.empty()) p.key = keys.front();
  const std::vector<double> box = b->nums("box"), at = b->nums("at");
  auto side = [](double v) { return v == 0 ? BoxSide::Min : v == 2 ? BoxSide::Max : BoxSide::Mid; };
  if (box.size() == 3) { p.bx = side(box[0]); p.by = side(box[1]); p.bz = side(box[2]); }
  if (at.size() == 3) { p.x = at[0]; p.y = at[1]; p.z = at[2]; }
}
void putFrame(Block& b, const WorkFrame& f) {
  b.set("orientation", int(f.orientation));
  putAxis(b.add("first"), f.first);
  putAxis(b.add("second"), f.second);
  putPoint(b.add("origin"), f.origin);
  b.set("x", std::vector<double>{f.tx[0], f.tx[1], f.tx[2]});
  b.set("y", std::vector<double>{f.ty[0], f.ty[1], f.ty[2]});
  b.set("z", std::vector<double>{f.tz[0], f.tz[1], f.tz[2]});
}
void getFrame(const Block* b, WorkFrame& f) {
  if (!b) return;
  f.orientation = enumOf(*b, "orientation", WorkFrame::Orientation::Typed, WorkFrame::Orientation::Model);
  getAxis(b->child("first"), f.first);
  getAxis(b->child("second"), f.second);
  getPoint(b->child("origin"), f.origin);
  const std::vector<double> x = b->nums("x"), y = b->nums("y"), z = b->nums("z");
  for (std::size_t i = 0; i < 3; ++i) {
    if (x.size() == 3) f.tx[i] = x[i];
    if (y.size() == 3) f.ty[i] = y[i];
    if (z.size() == 3) f.tz[i] = z[i];
  }
}

void putStock(Block& b, const Stock& s) {
  b.set("kind", int(s.kind));
  b.set("offsets", int(s.offsets));
  b.set("side", s.side); b.set("top", s.top); b.set("bottom", s.bottom);
  b.set("each", std::vector<double>{s.xLow, s.xHigh, s.yLow, s.yHigh, s.zLow, s.zHigh});
  b.set("roundUp", s.roundUp);
  b.set("size", std::vector<double>{s.width, s.depth, s.height});
  b.set("anchor", std::vector<double>{double(int(s.anchorX)), double(int(s.anchorY)), double(int(s.anchorZ))});
  b.set("offset", std::vector<double>{s.offsetX, s.offsetY, s.offsetZ});
  b.set("diameter", s.diameter); b.set("innerDiameter", s.innerDiameter); b.set("length", s.length);
  b.set("radial", s.radial); b.set("front", s.front); b.set("back", s.back);
  b.set("anchorAlong", int(s.anchorAlong));
  b.set("offsetAlong", s.offsetAlong);
  b.set("solid", int(s.solid));
}
void getStock(const Block* b, Stock& s) {
  if (!b) return;
  auto anchor = [](double v) { return v >= 0 && v <= 3 ? StockAnchor(int(v)) : StockAnchor::Middle; };
  s.kind = enumOf(*b, "kind", StockKind::FromPreviousSetup, StockKind::RelativeBox);
  s.offsets = enumOf(*b, "offsets", StockOffsets::EachSide, StockOffsets::SidesTopBottom);
  s.side = b->num("side"); s.top = b->num("top"); s.bottom = b->num("bottom");
  const std::vector<double> each = b->nums("each"), size = b->nums("size"), anchors = b->nums("anchor"), offset = b->nums("offset");
  if (each.size() == 6) { s.xLow = each[0]; s.xHigh = each[1]; s.yLow = each[2]; s.yHigh = each[3]; s.zLow = each[4]; s.zHigh = each[5]; }
  s.roundUp = b->num("roundUp");
  if (size.size() == 3) { s.width = size[0]; s.depth = size[1]; s.height = size[2]; }
  if (anchors.size() == 3) { s.anchorX = anchor(anchors[0]); s.anchorY = anchor(anchors[1]); s.anchorZ = anchor(anchors[2]); }
  if (offset.size() == 3) { s.offsetX = offset[0]; s.offsetY = offset[1]; s.offsetZ = offset[2]; }
  s.diameter = b->num("diameter"); s.innerDiameter = b->num("innerDiameter"); s.length = b->num("length");
  s.radial = b->num("radial"); s.front = b->num("front"); s.back = b->num("back");
  s.anchorAlong = anchor(b->num("anchorAlong"));
  s.offsetAlong = b->num("offsetAlong");
  s.solid = FeatureId(b->whole("solid"));
}

void putSelection(Block& b, const Selection& s) {
  b.set("kind", int(s.kind));
  text::setKeys(b, "keys", s.keys);
  if (!s.bodies.empty()) b.set("bodies", asNumbers(s.bodies));
  b.set("sketch", int(s.sketch));
  b.set("chain", int(s.chain));
  b.set("loops", int(s.loops));
  b.set("reverse", s.reverse);
  b.set("samePlane", s.samePlane);
  b.set("setupModel", s.setupModel);
  b.set("extend", std::vector<double>{s.startExtension, s.endExtension});
  b.set("rule", std::vector<double>{s.rule.minCornerRadius, s.rule.maxCornerRadius, s.rule.minDepth, s.rule.maxDepth,
                                    s.rule.includeHoles ? 1.0 : 0.0, s.rule.minHoleDiameter, s.rule.open ? 1.0 : 0.0});
  b.set("reuse", s.reuse);
}
void getSelection(const Block& b, Selection& s) {
  s.kind = enumOf(b, "kind", SelectKind::Points, SelectKind::Chain);
  s.keys = text::keysOf(b, "keys");
  s.bodies = fromNumbers<FeatureId>(b.nums("bodies"));
  s.sketch = FeatureId(b.whole("sketch"));
  s.chain = enumOf(b, "chain", ChainMode::Level, ChainMode::AsPicked);
  s.loops = enumOf(b, "loops", LoopFilter::Inner, LoopFilter::All);
  s.reverse = b.flag("reverse");
  s.samePlane = b.flag("samePlane");
  s.setupModel = b.flag("setupModel", true);
  const std::vector<double> extend = b.nums("extend"), rule = b.nums("rule");
  if (extend.size() == 2) { s.startExtension = extend[0]; s.endExtension = extend[1]; }
  if (rule.size() == 7) {
    s.rule.minCornerRadius = rule[0]; s.rule.maxCornerRadius = rule[1];
    s.rule.minDepth = rule[2]; s.rule.maxDepth = rule[3];
    s.rule.includeHoles = rule[4] != 0; s.rule.minHoleDiameter = rule[5]; s.rule.open = rule[6] != 0;
  }
  s.reuse = b.whole("reuse");
}

void putOperation(Block& b, const Operation& op, bool withPath) {
  b.set("id", op.id);
  b.set("name", op.name);
  putOperationSettings(b, op);
  b.set("notes", op.notes);
  b.set("optional", op.optional);
  b.set("locked", op.locked);
  b.set("state", int(op.state));
  b.set("message", op.message);
  b.set("stamp", wholeText(op.stamp));
  if (withPath && !op.path.empty()) putToolpath(b.add("toolpath"), op.path);
}
bool getOperation(const Block& b, Operation& op, std::string* why) {
  op.id = b.whole("id");
  op.name = b.str("name");
  op.strategy = b.str("strategy");
  op.tool = b.whole("tool");
  op.preset = b.str("preset");
  op.suppressed = b.flag("suppressed");
  op.after = fromNumbers<int>(b.nums("after"));
  if (const Block* values = b.child("values"))
    for (const auto& f : values->fields) op.values[f.first] = f.second;
  for (const Block& c : b.blocks) {
    if (c.tag == "pick") {
      std::vector<Selection>& list = op.picks[c.str("for")];
      for (const Block& s : c.blocks) {
        if (s.tag != "selection") continue;
        list.emplace_back();
        getSelection(s, list.back());
      }
    } else if (c.tag == "surfaces") {
      SurfaceGroup g;
      g.action = enumOf(c, "action", SurfaceAction::Fixture, SurfaceAction::Avoid);
      g.faces = text::keysOf(c, "faces");
      g.bodies = fromNumbers<FeatureId>(c.nums("bodies"));
      g.radial = c.num("radial");
      g.axial = c.num("axial");
      op.surfaces.push_back(g);
    }
  }
  op.notes = b.str("notes");
  op.optional = b.flag("optional");
  op.locked = b.flag("locked");
  op.state = enumOf(b, "state", OperationState::Failed, OperationState::NotGenerated);
  op.message = b.str("message");
  op.stamp = wholeOf(b.str("stamp"));
  if (const Block* path = b.child("toolpath")) {
    if (!getToolpath(*path, op.path, why)) return false;
  } else if (op.state == OperationState::Valid || op.state == OperationState::OutOfDate) {
    // Saved without its toolpath: there is nothing for "valid" to be true of.
    op.state = OperationState::NotGenerated;
  }
  return true;
}

void putPattern(Block& b, const Pattern& p) {
  b.set("kind", int(p.kind));
  putAxis(b.add("direction1"), p.direction1);
  putAxis(b.add("direction2"), p.direction2);
  b.set("spacing", std::vector<double>{p.spacing1, p.spacing2});
  b.set("counts", std::vector<double>{double(p.count1), double(p.count2), double(p.count)});
  putAxis(b.add("axis"), p.axis);
  putPoint(b.add("through"), p.through);
  b.set("angle", p.angle);
  b.set("equalSpacing", p.equalSpacing);
  putPoint(b.add("source"), p.source);
  for (const PointRef& t : p.targets) putPoint(b.add("target"), t);
  b.set("order", int(p.order));
  b.set("workOffset", p.workOffset);
}
void getPattern(const Block* b, Pattern& p) {
  if (!b) return;
  p.kind = enumOf(*b, "kind", PatternKind::Duplicate, PatternKind::Linear);
  getAxis(b->child("direction1"), p.direction1);
  getAxis(b->child("direction2"), p.direction2);
  const std::vector<double> spacing = b->nums("spacing"), counts = b->nums("counts");
  if (spacing.size() == 2) { p.spacing1 = spacing[0]; p.spacing2 = spacing[1]; }
  if (counts.size() == 3) { p.count1 = int(counts[0]); p.count2 = int(counts[1]); p.count = int(counts[2]); }
  getAxis(b->child("axis"), p.axis);
  getPoint(b->child("through"), p.through);
  p.angle = b->num("angle", 360);
  p.equalSpacing = b->flag("equalSpacing", true);
  getPoint(b->child("source"), p.source);
  for (const Block& c : b->blocks) {
    if (c.tag != "target") continue;
    p.targets.emplace_back();
    getPoint(&c, p.targets.back());
  }
  p.order = enumOf(*b, "order", RepeatOrder::ByTool, RepeatOrder::ByCopy);
  p.workOffset = b->whole("workOffset");
}

void putNode(Block& b, const Node& n, bool withPaths) {
  b.set("kind", int(n.kind));
  b.set("id", n.id);
  b.set("name", n.name);
  if (n.kind == Node::Kind::Operation) putOperation(b.add("operation"), n.op, withPaths);
  if (n.kind == Node::Kind::Pattern) putPattern(b.add("pattern"), n.pattern);
  if (n.kind == Node::Kind::Manual) {
    Block& m = b.add("manual");
    m.set("kind", int(n.manual.kind));
    m.set("text", n.manual.text);
    m.set("value", n.manual.value);
  }
  for (const Node& c : n.children) putNode(b.add("node"), c, withPaths);
}
bool getNode(const Block& b, Node& n, std::string* why) {
  n.kind = enumOf(b, "kind", Node::Kind::Manual, Node::Kind::Operation);
  n.id = b.whole("id");
  n.name = b.str("name");
  if (const Block* op = b.child("operation")) {
    if (!getOperation(*op, n.op, why)) return false;
  }
  getPattern(b.child("pattern"), n.pattern);
  if (const Block* m = b.child("manual")) {
    n.manual.kind = enumOf(*m, "kind", ManualKind::CallProgram, ManualKind::Comment);
    n.manual.text = m->str("text");
    n.manual.value = m->num("value");
  }
  for (const Block& c : b.blocks) {
    if (c.tag != "node") continue;
    n.children.emplace_back();
    if (!getNode(c, n.children.back(), why)) return false;
  }
  return true;
}

void getSetupDefinition(const Block& b, Setup& s) {
  s.kind = enumOf(b, "kind", SetupKind::Inspection, SetupKind::Milling);
  s.machine = b.whole("machine");
  s.subSpindle = b.flag("subSpindle");
  getFrame(b.child("frame"), s.frame);
  s.bodies = fromNumbers<FeatureId>(b.nums("bodies"));
  s.fixtures = fromNumbers<FeatureId>(b.nums("fixtures"));
  getStock(b.child("stock"), s.stock);
  s.safeZFrom = b.whole("safeZFrom");
  s.safeZOffset = b.num("safeZOffset");
  s.spunProfile = b.flag("spunProfile");
  s.spunTolerance = b.num("spunTolerance", 0.01);
  s.spunSmoothing = b.num("spunSmoothing");
  s.chuckFrom = b.whole("chuckFrom");
  s.chuckOffset = b.num("chuckOffset");
}

void putMachine(Block& b, const Machine& m) {
  b.set("id", m.id);
  b.set("name", m.name); b.set("vendor", m.vendor); b.set("model", m.model); b.set("description", m.description);
  b.set("milling", m.milling); b.set("turning", m.turning); b.set("cutting", m.cutting); b.set("additive", m.additive);
  b.set("toolChanger", m.toolChanger);
  b.set("toolCount", m.toolCount);
  b.set("toolChangeTime", m.toolChangeTime);
  b.set("post", m.post);
  b.set("modelFile", m.modelFile);
  b.set("retractAndReconfigure", m.retractAndReconfigure);
  b.set("feedMethod", m.feedMethod);
  b.set("feedTolerance", m.feedTolerance);
  for (const MachineItem& it : m.items) {
    Block& i = b.add("item");
    i.set("kind", int(it.kind));
    i.set("name", it.name);
    i.set("parent", it.parent);
    i.set("coordinate", std::string(1, it.coordinate));
    i.set("direction", std::vector<double>{it.dx, it.dy, it.dz});
    i.set("through", std::vector<double>{it.ox, it.oy, it.oz});
    i.set("travel", std::vector<double>{it.home, it.least, it.most});
    i.set("limited", it.limited);
    i.set("feeds", std::vector<double>{it.rapidFeed, it.maxFeed});
    i.set("preference", it.preference);
    i.set("tcp", it.tcp);
    i.set("resolution", it.resolution);
    i.set("spindle", it.spindle);
    i.set("speeds", std::vector<double>{it.minSpeed, it.maxSpeed});
    i.set("largestTool", std::vector<double>{it.maxToolLength, it.maxToolDiameter});
    i.set("stations", it.stations);
    i.set("power", std::vector<double>{it.power, it.peakTorque, it.torqueSpeed});
    i.set("reverseZ", it.reverseZ);
  }
}
void getMachine(const Block& b, Machine& m) {
  m.id = b.whole("id");
  m.name = b.str("name"); m.vendor = b.str("vendor"); m.model = b.str("model"); m.description = b.str("description");
  m.milling = b.flag("milling", true); m.turning = b.flag("turning"); m.cutting = b.flag("cutting"); m.additive = b.flag("additive");
  m.toolChanger = b.flag("toolChanger", true);
  m.toolCount = b.whole("toolCount");
  m.toolChangeTime = b.num("toolChangeTime");
  m.post = b.str("post");
  m.modelFile = b.str("modelFile");
  m.retractAndReconfigure = b.flag("retractAndReconfigure");
  m.feedMethod = b.whole("feedMethod");
  m.feedTolerance = b.num("feedTolerance");
  for (const Block& i : b.blocks) {
    if (i.tag != "item") continue;
    MachineItem it;
    it.kind = enumOf(i, "kind", MachineItem::Kind::SubSpindle, MachineItem::Kind::Static);
    it.name = i.str("name");
    it.parent = i.whole("parent", -1);
    const std::string letter = i.str("coordinate");
    if (!letter.empty()) it.coordinate = letter[0];
    const std::vector<double> dir = i.nums("direction"), through = i.nums("through"), travel = i.nums("travel"),
                              feeds = i.nums("feeds"), speeds = i.nums("speeds"), largest = i.nums("largestTool"), power = i.nums("power");
    if (dir.size() == 3) { it.dx = dir[0]; it.dy = dir[1]; it.dz = dir[2]; }
    if (through.size() == 3) { it.ox = through[0]; it.oy = through[1]; it.oz = through[2]; }
    if (travel.size() == 3) { it.home = travel[0]; it.least = travel[1]; it.most = travel[2]; }
    it.limited = i.flag("limited", true);
    if (feeds.size() == 2) { it.rapidFeed = feeds[0]; it.maxFeed = feeds[1]; }
    it.preference = i.whole("preference");
    it.tcp = i.flag("tcp");
    it.resolution = i.num("resolution");
    it.spindle = i.flag("spindle", true);
    if (speeds.size() == 2) { it.minSpeed = speeds[0]; it.maxSpeed = speeds[1]; }
    if (largest.size() == 2) { it.maxToolLength = largest[0]; it.maxToolDiameter = largest[1]; }
    it.stations = i.whole("stations");
    if (power.size() == 3) { it.power = power[0]; it.peakTorque = power[1]; it.torqueSpeed = power[2]; }
    it.reverseZ = i.flag("reverseZ");
    m.items.push_back(it);
  }
}

void putProgram(Block& b, const NcProgram& p) {
  b.set("id", p.id);
  b.set("name", p.name); b.set("fileName", p.fileName); b.set("comment", p.comment);
  b.set("folder", p.folder); b.set("extension", p.extension);
  b.set("post", p.post);
  b.set("useMachinePost", p.useMachinePost);
  b.set("cascadePost", p.cascadePost);
  b.set("unit", p.unit);
  b.set("reorderByTool", p.reorderByTool);
  b.set("openInEditor", p.openInEditor);
  b.set("operations", asNumbers(p.operations));
  b.set("firstOnly", asNumbers(std::vector<int>(p.firstOnly.begin(), p.firstOnly.end())));
  for (const auto& prop : p.properties) {
    Block& c = b.add("property");
    c.set("name", prop.first);
    c.set("value", prop.second);
  }
}
void getProgram(const Block& b, NcProgram& p) {
  p.id = b.whole("id");
  p.name = b.str("name"); p.fileName = b.str("fileName"); p.comment = b.str("comment");
  p.folder = b.str("folder"); p.extension = b.str("extension");
  p.post = b.str("post");
  p.useMachinePost = b.flag("useMachinePost", true);
  p.cascadePost = b.str("cascadePost");
  p.unit = b.whole("unit");
  p.reorderByTool = b.flag("reorderByTool");
  p.openInEditor = b.flag("openInEditor");
  p.operations = fromNumbers<int>(b.nums("operations"));
  for (int id : fromNumbers<int>(b.nums("firstOnly"))) p.firstOnly.insert(id);
  for (const Block& c : b.blocks)
    if (c.tag == "property") p.properties[c.str("name")] = c.str("value");
}

}  // namespace

void putSetupDefinition(Block& b, const Setup& s) {
  b.set("kind", int(s.kind));
  b.set("machine", s.machine);
  b.set("subSpindle", s.subSpindle);
  putFrame(b.add("frame"), s.frame);
  b.set("bodies", asNumbers(s.bodies));
  b.set("fixtures", asNumbers(s.fixtures));
  putStock(b.add("stock"), s.stock);
  b.set("safeZFrom", s.safeZFrom);
  b.set("safeZOffset", s.safeZOffset);
  b.set("spunProfile", s.spunProfile);
  b.set("spunTolerance", s.spunTolerance);
  b.set("spunSmoothing", s.spunSmoothing);
  b.set("chuckFrom", s.chuckFrom);
  b.set("chuckOffset", s.chuckOffset);
}

void putOperationSettings(Block& b, const Operation& op) {
  b.set("strategy", op.strategy);
  b.set("tool", op.tool);
  b.set("preset", op.preset);
  b.set("suppressed", op.suppressed);
  if (!op.after.empty()) b.set("after", asNumbers(op.after));
  if (!op.values.empty()) {
    Block& values = b.add("values");
    for (const auto& v : op.values) values.set(v.first, v.second);
  }
  for (const auto& pick : op.picks) {
    Block& c = b.add("pick");
    c.set("for", pick.first);
    for (const Selection& s : pick.second) putSelection(c.add("selection"), s);
  }
  for (const SurfaceGroup& g : op.surfaces) {
    Block& c = b.add("surfaces");
    c.set("action", int(g.action));
    text::setKeys(c, "faces", g.faces);
    if (!g.bodies.empty()) c.set("bodies", asNumbers(g.bodies));
    c.set("radial", g.radial);
    c.set("axial", g.axial);
  }
}

std::string writeMachine(const Machine& m) {
  Block b;
  b.tag = "machine";
  putMachine(b, m);
  return text::write(b);
}
bool readMachine(const std::string& textIn, Machine& out, std::string* why) {
  Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "machine") return refuse(why, "Not a machine");
  Machine m;
  getMachine(b, m);
  out = std::move(m);
  return true;
}

std::string writeDefaults(const Defaults& d) {
  Block b;
  b.tag = "defaults";
  for (const auto& strategy : d.user) {
    // A strategy's name may have blanks in it, which a key may not: it is a
    // value of its own.
    Block& s = b.add("strategy");
    s.set("name", strategy.first);
    Block& values = s.add("values");
    for (const auto& v : strategy.second) values.set(v.first, v.second);
  }
  return text::write(b);
}
bool readDefaults(const std::string& textIn, Defaults& out, std::string* why) {
  Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "defaults") return refuse(why, "Not a set of defaults");
  Defaults d;
  for (const Block& s : b.blocks) {
    if (s.tag != "strategy") continue;
    std::map<std::string, std::string>& mine = d.user[s.str("name")];
    if (const Block* values = s.child("values"))
      for (const auto& f : values->fields) mine[f.first] = f.second;
  }
  out = std::move(d);
  return true;
}

std::string writeTemplate(const Template& t) {
  Block b;
  b.tag = "template";
  b.set("name", t.name);
  b.set("description", t.description);
  for (const Operation& op : t.operations) putOperation(b.add("operation"), op, false);
  return text::write(b);
}
bool readTemplate(const std::string& textIn, Template& out, std::string* why) {
  Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "template") return refuse(why, "Not a template");
  Template t;
  t.name = b.str("name");
  t.description = b.str("description");
  for (const Block& c : b.blocks) {
    if (c.tag != "operation") continue;
    t.operations.emplace_back();
    if (!getOperation(c, t.operations.back(), why)) return false;
  }
  out = std::move(t);
  return true;
}

std::string writeJob(const Job& j, bool withToolpaths) {
  Block b;
  b.tag = "job";
  b.set("nextId", j.nextId);
  putLibrary(b.add("tools"), j.tools);
  for (const Machine& m : j.machines) putMachine(b.add("machine"), m);
  for (const Setup& s : j.setups) {
    Block& c = b.add("setup");
    c.set("id", s.id);
    c.set("name", s.name);
    putSetupDefinition(c, s);
    c.set("program", s.program);
    c.set("comment", s.comment);
    c.set("workOffset", s.workOffset);
    c.set("instances", s.instances);
    c.set("offsetStep", s.offsetStep);
    c.set("instanceOrder", int(s.instanceOrder));
    for (const Node& n : s.items) putNode(c.add("node"), n, withToolpaths);
  }
  for (const NcProgram& p : j.programs) putProgram(b.add("program"), p);
  return text::write(b);
}

bool readJob(const std::string& textIn, Job& out, std::string* why) {
  Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "job") return refuse(why, "Not a job");
  Job j;
  j.nextId = b.whole("nextId", 1);
  for (const Block& c : b.blocks) {
    if (c.tag == "tools") {
      if (!getLibrary(c, j.tools, why)) return false;
    } else if (c.tag == "machine") {
      j.machines.emplace_back();
      getMachine(c, j.machines.back());
    } else if (c.tag == "setup") {
      j.setups.emplace_back();
      Setup& s = j.setups.back();
      s.id = c.whole("id");
      s.name = c.str("name");
      getSetupDefinition(c, s);
      s.program = c.str("program");
      s.comment = c.str("comment");
      s.workOffset = c.whole("workOffset");
      s.instances = c.whole("instances", 1);
      s.offsetStep = c.whole("offsetStep", 1);
      s.instanceOrder = enumOf(c, "instanceOrder", RepeatOrder::ByTool, RepeatOrder::ByCopy);
      for (const Block& n : c.blocks) {
        if (n.tag != "node") continue;
        s.items.emplace_back();
        if (!getNode(n, s.items.back(), why)) return false;
      }
    } else if (c.tag == "program") {
      j.programs.emplace_back();
      getProgram(c, j.programs.back());
    }
  }
  out = std::move(j);
  return true;
}

}  // namespace fc::cam
