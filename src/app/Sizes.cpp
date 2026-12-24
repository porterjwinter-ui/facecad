// The sizes of what is selected, on the model, changed where they are shown;
// and the distance to whatever the cursor is over while Alt is held.
//
// A face or an edge is the size it is because of a few numbers: the sketch
// dimensions on the curves it was drawn from, and the distance (or radius, or
// depth) of the step that made it. Click one face or one edge and those
// numbers appear on it, each saying where it lives; type in one and the model
// follows, without the sketch or the step being opened.
#include "MainWindow.hpp"
#include "Build.hpp"

#include "Assist.hpp"
#include "AppearancePanel.hpp"
#include "CommandPanel.hpp"
#include "CommandRegistry.hpp"
#include "Measure.hpp"
#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Materials.hpp"
#include "Theme.hpp"
#include "Timeline.hpp"
#include "Units.hpp"
#include "Viewport.hpp"

#include <QApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QPushButton>
#include <QTimer>

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>

#include <BRepAdaptor_Curve.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Circ.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>

namespace {

// A number as a person would write it: no trailing zeros.
QString plain(double v, int places) {
  QString s = QString::number(v, 'f', places);
  if (s.contains('.')) {
    while (s.endsWith('0')) s.chop(1);
    if (s.endsWith('.')) s.chop(1);
  }
  return s == "-0" ? QString("0") : s;
}

struct Flat { double u, v; };

// Points along an edge: its ends, and three between.
std::vector<gp_Pnt> along(const TopoDS_Edge& e) {
  std::vector<gp_Pnt> out;
  try {
    BRepAdaptor_Curve c(e);
    const double a = c.FirstParameter(), b = c.LastParameter();
    for (int i = 0; i <= 4; ++i) out.push_back(c.Value(a + (b - a) * i / 4.0));
  } catch (...) {
    out.clear();
  }
  return out;
}

double toSegment(const Flat& p, double x0, double y0, double x1, double y1) {
  const double dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
  double t = len2 > 0 ? ((p.u - x0) * dx + (p.v - y0) * dy) / len2 : 0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(p.u - (x0 + t * dx), p.v - (y0 + t * dy));
}

}  // namespace

// The sizes of one face or edge, into mySizes: worked out for what is selected
// (updateSizes()), and for an edge clicked to find where its length comes from
// (linkFor()).
void MainWindow::fillSizes(const fc::ElementKey& key, const TopoDS_Shape& shape) {
  const fc::Feature* f = myDoc.feature(myDoc.makerOf(key));
  mySizesStep = f ? f->id : 0;
  // The edges of what is selected, as points.
  std::vector<std::vector<gp_Pnt>> edges;
  if (shape.ShapeType() == TopAbs_EDGE) edges.push_back(along(TopoDS::Edge(shape)));
  else for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) edges.push_back(along(TopoDS::Edge(ex.Current())));
  edges.erase(std::remove_if(edges.begin(), edges.end(), [](const auto& e) { return e.empty(); }), edges.end());
  gp_XYZ sum(0, 0, 0);
  int count = 0;
  for (const auto& e : edges) for (const gp_Pnt& p : e) { sum += p.XYZ(); ++count; }
  const gp_Pnt middle = count ? gp_Pnt(sum / double(count)) : gp_Pnt();
  mySizesFrom = middle;

  // The sizes of the step itself, called what its command calls them.
  const cmd::Def* def = nullptr;
  if (f)
    if (auto it = f->props.find("cmd"); it != f->props.end()) def = cmd::Registry::instance().find(QString::fromStdString(it->second));
  auto stepSizes = [&](const gp_Pnt& at, std::size_t most, bool lengthsOnly) {
    if (!f) return;
    std::size_t added = 0;
    for (const auto& q : f->params) {
      if (added >= most) break;
      bool measure = false;
      if (def) {
        for (const cmd::Input& in : def->inputs)
          if (in.id.toStdString() == q.name)
            measure = in.kind == cmd::Kind::Distance || in.kind == cmd::Kind::Length ||
                      (!lengthsOnly && in.kind == cmd::Kind::Angle);
      } else {
        static const char* const kInternal[] = {"tool", "profile", "op", "u", "v"};
        measure = !q.plain && (!lengthsOnly || !q.isAngle);
        for (const char* k : kInternal) if (q.name == k) measure = false;
      }
      if (!measure || (q.expression.empty() && std::abs(q.value) < 1e-9)) continue;
      SizeRef s;
      s.feature = f->id;
      s.param = q.name;
      s.at = at;
      s.angle = q.isAngle;
      s.mm = q.isAngle ? 0 : q.value;
      // Which size of the step it is, in a word.
      QString called = QString::fromStdString(q.name);
      if (def) for (const cmd::Input& in : def->inputs) if (in.id.toStdString() == q.name) called = in.label;
      // The number, always; what it is worked out from goes with its name.
      s.value = q.isAngle ? plain(q.value * 180.0 / M_PI, 3) : plain(units::show(q.value), units::places());
      s.unit = q.isAngle ? QString::fromUtf8("°") : units::name();
      s.tag = QString::fromStdString(f->name) + QString::fromUtf8(" \u00B7 ") + called +
              (q.expression.empty() ? QString() : " = " + QString::fromStdString(q.expression));
      mySizes.push_back(s);
      ++added;
    }
  };

  const fc::Feature* sf = f && f->profileOf ? myDoc.feature(f->profileOf) : nullptr;
  if (sf && sf->sketch) {
    const auto& sk = *sf->sketch;
    const SketchPlane pl = planeOf(sf->id);
    const gp_Vec n(pl.normal);
    const double tol = 1e-3;
    // Each edge flat on the sketch's plane; one that comes down to a point
    // runs the way the step went, and is as long as the step is deep.
    std::vector<std::vector<Flat>> flat;
    const std::vector<gp_Pnt>* axial = nullptr;
    double lift = 0;
    bool level = false;
    for (const auto& e : edges) {
      std::vector<Flat> uv;
      for (const gp_Pnt& p : e) { Flat q; pl.to2d(p, q.u, q.v); uv.push_back(q); }
      bool point = true;
      for (const Flat& q : uv) if (std::hypot(q.u - uv.front().u, q.v - uv.front().v) > tol) point = false;
      if (point && e.front().Distance(e.back()) > tol) { if (!axial) axial = &e; }
      else {
        // The sizes are drawn level with the first edge that lies flat.
        if (flat.empty()) { lift = gp_Vec(pl.origin, e.front()).Dot(n); level = true; }
        flat.push_back(uv);
      }
    }
    if (count && !level) lift = gp_Vec(pl.origin, middle).Dot(n);
    // The curves of the sketch that those edges were drawn from.
    using G = fc::sketch::GeomType;
    std::vector<fc::sketch::EntityId> drawn;
    for (const auto& ent : sk.entities()) {
      auto pv = [&](std::size_t i) { return i < ent.params.size() ? sk.paramValue(ent.params[i]) : 0.0; };
      for (const auto& uv : flat) {
        bool all = !uv.empty();
        for (const Flat& q : uv) {
          double d = 1e9;
          if (ent.type == G::Line && ent.params.size() >= 4) d = toSegment(q, pv(0), pv(1), pv(2), pv(3));
          else if ((ent.type == G::Circle || ent.type == G::Arc) && ent.params.size() >= 3)
            d = std::abs(std::hypot(q.u - pv(0), q.v - pv(1)) - pv(2));
          if (d > tol) { all = false; break; }
        }
        if (all) { drawn.push_back(ent.id); break; }
      }
    }
    // The dimensions on those curves.
    using C = fc::sketch::ConstraintType;
    for (const auto& c : sk.constraints()) {
      if (mySizes.size() >= 4) break;
      if (!c.isDimension() || !c.driving || c.type == C::Offset) continue;
      // Only a dimension someone put on the sketch: it has a name (d1). What
      // holds a point to the origin, or anything else the sketch keeps for
      // itself, is stored like a dimension but is not one, and changing it
      // from here moved the sketch off the point it was tied to.
      if (c.name.empty()) continue;
      bool on = false;
      for (const auto id : c.operands) if (std::find(drawn.begin(), drawn.end(), id) != drawn.end()) on = true;
      if (!on) continue;
      // Where it goes: the middle of what it is between.
      double su = 0, sv = 0;
      int got = 0;
      std::vector<Flat> ends;      // what it runs between, for its line
      for (std::size_t i = 0; i < c.operands.size(); ++i) {
        const auto* ent = sk.entity(c.operands[i]);
        if (!ent) continue;
        auto pv = [&](std::size_t k) { return k < ent->params.size() ? sk.paramValue(ent->params[k]) : 0.0; };
        const int part = i < c.operandPart.size() ? c.operandPart[i] : -1;
        double u = 0, v = 0;
        bool ok = false;
        const bool across = c.type == C::Radius || c.type == C::Diameter;
        if (part >= 0 && !across) { ok = sk.pointAt(c.operands[i], part, u, v); if (ok) ends.push_back({u, v}); }
        if (!ok && ent->type == G::Line && ent->params.size() >= 4) {
          u = (pv(0) + pv(2)) / 2; v = (pv(1) + pv(3)) / 2; ok = true;
          ends.push_back({pv(0), pv(1)});
          ends.push_back({pv(2), pv(3)});
        }
        if (!ok && (ent->type == G::Circle || ent->type == G::Arc) && ent->params.size() >= 3) {
          const bool round = c.type == C::Radius || c.type == C::Diameter;
          u = pv(0); v = pv(1); ok = true;
          if (round) {
            // Across it (or out from its middle), level with the sketch.
            ends.push_back({pv(0) - (c.type == C::Diameter ? pv(2) : 0), pv(1)});
            ends.push_back({pv(0) + pv(2), pv(1)});
          } else {
            ends.push_back({u, v});
          }
        }
        if (!ok && ent->type == G::Point && ent->params.size() >= 2) { u = pv(0); v = pv(1); ok = true; ends.push_back({u, v}); }
        if (ok) { su += u; sv += v; ++got; }
      }
      if (!got) continue;
      SizeRef s;
      s.feature = sf->id;
      s.dim = c.id;
      s.at = pl.to3d(su / got, sv / got).Translated(n * lift);
      s.angle = c.type == C::Angle;
      if (!s.angle && ends.size() >= 2 &&
          std::hypot(ends.front().u - ends.back().u, ends.front().v - ends.back().v) > tol) {
        s.span = true;
        s.a = pl.to3d(ends.front().u, ends.front().v).Translated(n * lift);
        s.b = pl.to3d(ends.back().u, ends.back().v).Translated(n * lift);
      }
      const double shown = std::fabs(fc::sketch::Sketch::toUser(c));
      s.mm = s.angle ? 0 : shown;
      s.value = s.angle ? plain(shown, 3) : plain(units::show(shown), units::places());
      s.prefix = c.type == C::Diameter ? QString::fromUtf8("⌀") : c.type == C::Radius ? QString("R") : QString();
      s.unit = s.angle ? QString::fromUtf8("°") : units::name();
      s.tag = QString::fromStdString(sf->name) + (c.name.empty() ? QString() : QString::fromUtf8(" · ") + QString::fromStdString(c.name)) +
              (c.expression.empty() ? QString() : " = " + QString::fromStdString(c.expression));
      mySizes.push_back(s);
    }
    // How far the step went, on an edge that runs that way.
    if (axial) {
      const std::size_t before = mySizes.size();
      stepSizes(gp_Pnt((axial->front().XYZ() + axial->back().XYZ()) / 2.0), 1, true);
      if (mySizes.size() > before) { mySizes.back().span = true; mySizes.back().a = axial->front(); mySizes.back().b = axial->back(); }
    }
  } else {
    stepSizes(middle, 3, false);
    // Which way each one runs: the edge that is that long (or the circle
    // that is that big), on what is selected if there is one, else the
    // nearest on the body. Two sizes never share a direction.
    struct Run { gp_Pnt a, b; bool own; double far; };
    auto runsOf = [&](double mm) {
      std::vector<Run> out;
      if (mm <= 1e-9 || myDoc.body().isNull()) return out;
      auto look = [&](const TopoDS_Shape& in, bool own) {
        for (TopExp_Explorer ex(in, TopAbs_EDGE); ex.More(); ex.Next()) {
          try {
            BRepAdaptor_Curve c(TopoDS::Edge(ex.Current()));
            const gp_Pnt p0 = c.Value(c.FirstParameter()), p1 = c.Value(c.LastParameter());
            Run r{p0, p1, own, 0};
            bool fits = false;
            if (c.GetType() == GeomAbs_Line) fits = std::abs(p0.Distance(p1) - mm) < 1e-6 * std::max(1.0, mm);
            else if (c.GetType() == GeomAbs_Circle) {
              const gp_Circ k = c.Circle();
              const gp_Pnt rim = c.Value(c.FirstParameter());
              if (std::abs(k.Radius() - mm) < 1e-6 * std::max(1.0, mm)) { r.a = k.Location(); r.b = rim; fits = true; }
              else if (std::abs(2 * k.Radius() - mm) < 1e-6 * std::max(1.0, mm)) {
                r.a = rim; r.b = k.Location().Translated(gp_Vec(rim, k.Location())); fits = true;
              }
            }
            if (!fits) continue;
            r.far = gp_Pnt((r.a.XYZ() + r.b.XYZ()) / 2.0).Distance(middle);
            out.push_back(r);
          } catch (...) {
          }
        }
      };
      look(shape, true);
      // An edge is asked only about itself: its own length, not the other
      // sizes of the shape it belongs to.
      if (shape.ShapeType() != TopAbs_EDGE) look(myDoc.body().shape(), false);
      std::stable_sort(out.begin(), out.end(), [](const Run& x, const Run& y) {
        return x.own != y.own ? x.own : x.far < y.far;
      });
      return out;
    };
    std::vector<gp_Vec> used;
    for (SizeRef& s : mySizes) {
      if (s.angle) continue;
      const std::vector<Run> runs = runsOf(std::abs(s.mm));
      const Run* pick = nullptr;
      for (const Run& r : runs) {
        const gp_Vec way(r.a, r.b);
        bool fresh = way.Magnitude() > 1e-9;
        for (const gp_Vec& u : used) if (fresh && way.IsParallel(u, 1e-3)) fresh = false;
        if (fresh) { pick = &r; break; }
      }
      if (!pick) continue;
      used.push_back(gp_Vec(pick->a, pick->b));
      s.span = true;
      s.a = pick->a;
      s.b = pick->b;
    }
  }

  // One edge selected: the size that is ITS size and no other -- its length
  // if it is straight, its radius or diameter if it is round. Where it sits
  // is the business of other sizes, and they are not shown.
  if (!mySizes.empty() && shape.ShapeType() == TopAbs_EDGE) {
    bool straight = false;
    gp_Pnt e0, e1;
    try {
      BRepAdaptor_Curve c(TopoDS::Edge(shape));
      straight = c.GetType() == GeomAbs_Line;
      e0 = c.Value(c.FirstParameter());
      e1 = c.Value(c.LastParameter());
    } catch (...) {
    }
    const gp_Vec edge(e0, e1);
    mySizes.erase(std::remove_if(mySizes.begin(), mySizes.end(), [&](const SizeRef& s) {
      if (!straight) return s.dim ? s.prefix.isEmpty() : !s.span;
      if (!s.span || edge.Magnitude() < 1e-9) return true;
      const gp_Vec run(s.a, s.b);
      return run.Magnitude() < 1e-9 || std::abs(run.Magnitude() - edge.Magnitude()) > 1e-6 * std::max(1.0, edge.Magnitude()) ||
             !run.IsParallel(edge, 1e-3);
    }), mySizes.end());
  }
}

void MainWindow::updateSizes() {
  mySizes.clear();
  const bool busy = mySketch->active() || myPanel->running() || myMeasuring || myViewport->pickingPlane() ||
                    (myAppearance && myAppearance->isOpen());
  const auto& keys = myViewport->selectionKeys();
  TopoDS_Shape shape;
  if (!busy && keys.size() == 1 && refs::isCell(keys.front()) &&
      (keys.front().kind == fc::Kind::Face || keys.front().kind == fc::Kind::Edge) &&
      myViewport->selectionShape(shape) && !shape.IsNull() &&
      // (Not on a part the fits have moved: its sizes are of where it was modelled.)
      myViewport->shownPlacement(keys.front()).Form() == gp_Identity)
    fillSizes(keys.front(), shape);

  // One chip per size; the ones not needed are put away.
  while (mySizeChips.size() < mySizes.size()) {
    auto* chip = new SizeChip(myViewport);
    liftCard(chip);
    const std::size_t i = mySizeChips.size();
    // (Both of these come a turn later: if a rebuild is running in the
    // background by then, when it is over.)
    connect(chip, &SizeChip::edited, this, [this, i](QString text) {
      build::whenIdle(this, [this, i, text] { applySize(i, text); });
    }, Qt::QueuedConnection);
    connect(chip, &SizeChip::scrubbed, this, [this, i](QString text) { previewSize(i, text); });
    connect(chip, &SizeChip::scrubDone, this, [this](bool changed) {
      if (mySizeTimer) mySizeTimer->stop();
      mySizeSlow = false;
      // Let go where it started: the look goes. Let go somewhere else: it
      // stays until the real change is in (applySize()), so the model as it
      // was never comes back in between.
      if (changed) return;
      myViewport->setGhostQuick(false);
      myViewport->setGhost(TopoDS_Shape());
      updateGuards();                    // as the model is, not as the look had it
    });
    connect(chip, &SizeChip::named, this, [this, i](QString name) {
      build::whenIdle(this, [this, i, name] { nameSize(i, name); });
    }, Qt::QueuedConnection);
    connect(chip, &SizeChip::pointedAt, this, [this, i](bool on) { myViewport->setHotSizeLine(on ? int(i) : -1); });
    mySizeChips.push_back(chip);
  }
  for (std::size_t i = 0; i < mySizeChips.size(); ++i) {
    if (i < mySizes.size()) {
      const SizeRef& s = mySizes[i];
      mySizeChips[i]->setSize(s.prefix, s.value, s.unit, s.tag);
      mySizeChips[i]->show();
    } else {
      mySizeChips[i]->hide();
    }
  }
  // Each one's line on the canvas, where it has something to run along.
  std::vector<Viewport::SizeLine> lines;
  for (const SizeRef& s : mySizes) lines.push_back(s.span ? Viewport::SizeLine{s.a, s.b, mySizesFrom} : Viewport::SizeLine{s.at, s.at, mySizesFrom});
  myViewport->setSizeLines(std::move(lines));
  placeSizes();
}

void MainWindow::placeSizes() {
  const QSize v = myViewport->size();
  std::vector<QRect> taken;
  for (std::size_t i = 0; i < mySizes.size() && i < mySizeChips.size(); ++i) {
    SizeChip* chip = mySizeChips[i];
    if (!chip->isVisibleTo(myViewport)) continue;
    // On its line, in the middle; one with no line sits where it applies.
    QPointF at = myViewport->toScreen(mySizes[i].at), a2, b2;
    if (myViewport->sizeLineAt(i, a2, b2)) at = (a2 + b2) / 2;
    QRect r(QPoint(int(at.x()) - chip->width() / 2, int(at.y()) - chip->height() / 2), chip->size());
    // Not on top of one another: the later one steps down.
    for (int tries = 0; tries < 6; ++tries) {
      bool clash = false;
      for (const QRect& t : taken) if (t.adjusted(-4, -4, 4, 4).intersects(r)) { r.moveTop(t.bottom() + 6); clash = true; }
      if (!clash) break;
    }
    r.moveLeft(std::clamp(r.left(), 8, std::max(8, v.width() - r.width() - 8)));
    const int floor = myDock ? myDock->geometry().top() - 8 : v.height() - 8;
    r.moveTop(std::clamp(r.top(), 8, std::max(8, floor - r.height())));
    taken.push_back(r);
    if (chip->pos() != r.topLeft()) chip->move(r.topLeft());
    chip->raise();
  }
}

void MainWindow::editSize(const SizeRef& asked, const std::string& typed, QString& why) {
    // A size that is tied to a name is not changed here: the thing it is
    // tied to is. Typing 30 on a height that reads "= Box1_dz" changes
    // Box1_dz, and everything else that refers to it follows -- the tie is
    // never cut, and no second number is made beside the first. The name is
    // followed to its end: to a parameter of the design, or to the sketch
    // dimension it names. A size worked out by a formula (width / 2) has no
    // one thing to change, and says so.
    SizeRef s = asked;
    auto isName = [](const std::string& e) {
      if (e.empty() || !(std::isalpha(static_cast<unsigned char>(e[0])))) return false;
      for (char ch : e) if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_')) return false;
      return true;
    };
    auto trim = [](std::string e) {
      while (!e.empty() && std::isspace(static_cast<unsigned char>(e.back()))) e.pop_back();
      while (!e.empty() && std::isspace(static_cast<unsigned char>(e.front()))) e.erase(e.begin());
      return e;
    };
    for (int hop = 0; hop < 16; ++hop) {
      std::string expr;
      if (s.dim) {
        const fc::Feature* f = myDoc.feature(s.feature);
        const auto* c = f && f->sketch ? f->sketch->constraint(s.dim) : nullptr;
        if (c) expr = c->expression;
      } else if (const fc::Feature* f = myDoc.feature(s.feature)) {
        for (const auto& q : f->params) if (q.name == s.param) expr = q.expression;
      }
      expr = trim(expr);
      if (expr.empty()) break;                       // a number of its own: changed below
      if (!isName(expr)) { why = QString("it is worked out from %1 - change that").arg(QString::fromStdString(expr)); return; }
      // A parameter of the design: the end of the line, unless it too is
      // just another name.
      bool done = false;
      for (int deeper = 0; deeper < 16 && !done; ++deeper) {
        const fc::Parameter* up = nullptr;
        for (const auto& u : myDoc.userParameters()) if (u.name == expr) up = &u;
        if (!up) break;
        const std::string next = trim(up->expression);
        if (isName(next)) { expr = next; continue; }
        double number = 0;
        if (!next.empty() && !fc::sketch::isPlainNumber(next, number)) {
          why = QString("%1 is worked out from %2 - change that").arg(QString::fromStdString(expr), QString::fromStdString(next));
          return;
        }
        why = QString::fromStdString(myDoc.setUserParameter(expr, typed));
        return;
      }
      // A sketch dimension, by the name it is published under.
      bool found = false;
      for (const auto& f : myDoc.features()) {
        if (!f.sketch || found) continue;
        for (const auto& c : f.sketch->constraints())
          if (c.isDimension() && !c.name.empty() && f.name + "_" + c.name == expr) {
            s = SizeRef();
            s.feature = f.id;
            s.dim = c.id;
            found = true;
            break;
          }
      }
      if (!found) { why = QString("it is tied to %1, which is not a size of the design").arg(QString::fromStdString(expr)); return; }
    }
    if (s.dim) {
      // As typing in the sketch does: a plain number is the value, anything
      // else an expression it stays bound to.
      fc::Feature* f = myDoc.feature(s.feature);
      auto* sk = f && f->sketch ? f->sketch.get() : nullptr;
      const auto* c = sk ? sk->constraint(s.dim) : nullptr;
      if (!c) { why = "that size is gone"; return; }
      const double before = c->value;
      const std::string beforeExpr = c->expression;
      const bool angle = c->type == fc::sketch::ConstraintType::Angle;
      double n = 0;
      if (fc::sketch::isPlainNumber(typed, n)) {
        if (!angle) n = units::take(n);
        double v = fc::sketch::Sketch::fromUser(*c, n);
        if (c->value < 0 && v > 0) v = -v;
        sk->setExpression(s.dim, "");
        sk->setValue(s.dim, v);
      } else {
        double v = 0;
        std::string err;
        if (!sk->evaluate(typed, v, &err, s.dim)) { why = QString::fromStdString(err.empty() ? "that is not a number" : err); return; }
        sk->setExpression(s.dim, typed);
        sk->setValue(s.dim, fc::sketch::Sketch::fromUser(*c, v));
      }
      const auto d = sk->solve();
      if (d.status == fc::sketch::SolveStatus::Failed || d.status == fc::sketch::SolveStatus::Conflicting) {
        sk->setExpression(s.dim, beforeExpr);
        sk->setValue(s.dim, before);
        sk->solve();
        why = "the sketch does not solve at that size";
      }
    } else {
      why = QString::fromStdString(myDoc.setParamExpression(s.feature, s.param, typed));
    }
  }

// While a size is dragged: the model with that size, built and shown and put
// back. As often as the cursor rests for a moment, not at every pixel -- and
// just the result, nothing worked out about what changed.
void MainWindow::previewSize(std::size_t index, const QString& text) {
  mySizePending = index;
  mySizePendingText = text;
  if (!mySizeTimer) {
    mySizeTimer = new QTimer(this);
    mySizeTimer->setSingleShot(true);
    mySizeTimer->setInterval(25);
    connect(mySizeTimer, &QTimer::timeout, this, [this] {
      // (The last look is still being built in the background: this one
      // waits its turn, and by then is of wherever the cursor has got to.)
      if (build::busy()) { mySizeTimer->start(); return; }
      runSizePreview();
    });
  }
  if (!mySizeTimer->isActive()) mySizeTimer->start();
}

// The look itself. False when there is nothing to look at now.
bool MainWindow::runSizePreview() {
      if (build::busy()) return false;
      if (mySizePending >= mySizes.size() || mySketch->active() || myPanel->running() || myDoc.previewing()) return false;
      const SizeRef s = mySizes[mySizePending];
      QString why;
      // When the whole design is slow to build (threads, lettering further
      // down the timeline), the look while dragging is of the design built
      // only as far as the step being changed. Letting go builds all of it.
      const std::size_t at = mySizesStep ? myDoc.indexOf(mySizesStep) : myDoc.features().size();
      const bool shortened = mySizeSlow && at + 1 < myDoc.features().size() && myDoc.marker() == 0;
      QElapsedTimer took;
      took.start();
      const fc::RecomputeReport rep = myDoc.beginPreview([&] {
        editSize(s, mySizePendingText.trimmed().toStdString(), why);
        if (shortened) myDoc.setMarker(at + 1);
      });
      if (!shortened) mySizeSlow = took.elapsed() > 120;
      if (rep.ok && why.isEmpty() && !myDoc.body().isNull()) {
        myViewport->setGhostQuick(true);
        myViewport->setGhostTint(QColor());
        myViewport->setGhost(myDoc.body().shape());
      }
      // The guards, as the model would be at this size: one that breaks is
      // seen to break before the size is let go. (Not from a look that leaves
      // the later steps out: what they are between may not be in it.)
      if (!shortened) updateGuards();
      myDoc.endPreview();
      return true;
}

// The look that is waiting for the cursor to rest, now.
bool MainWindow::flushSizePreview() {
  if (!mySizeTimer || !mySizeTimer->isActive()) return false;
  mySizeTimer->stop();
  return runSizePreview();
}

bool MainWindow::applySize(std::size_t index, const QString& text) {
  if (index >= mySizes.size() || mySketch->active() || myPanel->running()) return false;
  const SizeRef s = mySizes[index];
  const std::string typed = text.trimmed().toStdString();
  QString why;
  const QString label = s.tag.section(" = ", 0, 0) + " = " + text.trimmed();
  // The look put up while it was dragged stays until this, the real thing,
  // is built and on the canvas.
  if (mySizeTimer) mySizeTimer->stop();
  const fc::RecomputeReport rep = myDoc.transact(label.toStdString(), [&] { editSize(s, typed, why); });
  const bool ok = why.isEmpty() && rep.ok;
  if (ok) status(label);
  else status(QString("%1 could not be done: %2").arg(label, why.isEmpty() ? QString::fromStdString(rep.error) : why));
  refreshAll();
  myViewport->setGhostQuick(false);
  myViewport->setGhost(TopoDS_Shape());
  myViewport->setFocus();
  return ok;
}

// Alt held, one thing selected, the cursor on another: how far apart.
void MainWindow::updateAltMeasure() {
  // The cursor on the figure itself: it stays where it is, to be clicked
  // (which pins that distance as a guard) -- what is under it is not what is
  // being measured to.
  if (held("updateAltMeasure", [this] { updateAltMeasure(); })) return;
  if (myAltOn && myAltHeld && myViewport->measureFigure().contains(myAltCursor)) return;
  bool on = false;
  if (myAltHeld && !mySketch->active() && !myPanel->running() &&
      !myMeasuring && myViewport->hasHover()) {
    const auto& keys = myViewport->selectionKeys();
    const fc::ElementKey over = myViewport->hoverKey();
    TopoDS_Shape a, b;
    if (keys.size() == 1 && refs::isCell(keys.front()) && refs::isCell(over) && !(keys.front() == over) &&
        myViewport->selectionShape(a) && myViewport->shapeOf(over, b)) {
      // (Between parts where they stand, as the canvas shows them.)
      const Measurement m = measureShapes({myViewport->asShown(a), myViewport->asShown(b)});
      if (m.ok && m.hasLine) {
        // Just the figure: what it is between is on the screen already.
        const int colon = m.text.indexOf(": ");
        myViewport->setMeasureLine(true, gp_Pnt(m.ax, m.ay, m.az), gp_Pnt(m.bx, m.by, m.bz),
                                   colon >= 0 ? m.text.mid(colon + 2) : m.text);
        myAltValue = m.value;
        myAltA = keys.front();
        myAltB = over;
        on = true;
      }
    }
  }
  if (!on && myAltOn) myViewport->setMeasureLine(false);
  myAltOn = on;
}

// ------------------------------------------------------------ small comforts

QString MainWindow::factsText() const { return myFacts ? myFacts->text() : QString(); }

// "60 x 40 x 24 mm  .  41 g": how big the part is and what it weighs, said
// all the time rather than asked for.
void MainWindow::updateFacts() {
  if (!myFacts) return;
  QString text;
  if (!myDoc.body().isNull() && !mySketch->active()) {
    try {
      Bnd_Box box;
      BRepBndLib::Add(myDoc.body().shape(), box);
      if (!box.IsVoid()) {
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        const double gap = box.GetGap();
        auto side = [&](double a, double b) { return plain(units::show(b - a - 2 * gap), 1); };
        double grams = 0;
        for (const auto& b : myDoc.bodies()) {
          const Material* m = materialNamed(QString::fromStdString(myDoc.prop("material." + std::to_string(b.id))));
          grams += fc::measuredVolume(b.shape).Mass() / 1000.0 * (m ? m->density : 7.85);
        }
        text = QString::fromUtf8("%1 \u00D7 %2 \u00D7 %3 %4   \u00B7   %5 %6")
                   .arg(side(x0, x1), side(y0, y1), side(z0, z1), units::name())
                   .arg(plain(grams >= 1000 ? grams / 1000 : grams, grams >= 1000 ? 2 : 1), QString(grams >= 1000 ? "kg" : "g"));
      }
    } catch (...) {
      text.clear();
    }
  }
  myFacts->setText(text);
  myFacts->setVisible(!text.isEmpty());
}

void MainWindow::showDone(const QString& what) {
  QList<QAction*> acts;
  if (QAction* undo = action("Undo")) acts << undo;
  acts << myEditLastAct;
  myDone->setActions(acts, nullptr, what);
  myDone->show();
  myDoneTimer->start();
  placeAssist();
}

bool MainWindow::repeatLast() {
  if (mySketch->active() || myPanel->running() || !myPanel->canRepeat() || !myViewport->hasSelection()) return false;
  closeAppearance();
  const QString name = myPanel->repeatName();
  if (!myPanel->repeat()) return false;
  if (myPanel->running()) armCommand(action(name));
  return true;
}

// The part built again in front of you, a step at a time. Nothing is changed:
// each stage is a look at the design rolled back that far, and at the end it
// is as it was.
void MainWindow::playBuild() {
  const std::size_t n = myDoc.features().size();
  if (n < 2 || mySketch->active() || myPanel->running() || myDoc.previewing()) return;
  myStep->hide();
  myDone->hide();
  myViewport->clearSelection();
  const int each = int(std::clamp<std::size_t>(7000 / n, 120, 450));
  for (std::size_t i = 1; i <= n; ++i) {
    myDoc.beginPreview([&] { myDoc.setMarker(i >= n ? 0 : i); });
    myViewport->rebuildFromDocument();
    myTimeline->refresh();
    myTimeline->setSelected(myDoc.features()[i - 1].id);
    status(QString("%1  %2 / %3").arg(QString::fromStdString(myDoc.features()[i - 1].name)).arg(i).arg(n));
    myViewport->repaint();
    myTimeline->repaint();
    // The picture stays up for a moment; clicks wait until it is over.
    QEventLoop wait;
    QTimer::singleShot(each, &wait, &QEventLoop::quit);
    wait.exec(QEventLoop::ExcludeUserInputEvents);
    myDoc.endPreview();
  }
  myTimeline->setSelected(0);
  refreshAll();
  status(QString("%1 steps").arg(n));
}
