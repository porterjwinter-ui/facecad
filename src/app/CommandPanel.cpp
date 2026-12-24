#include "CommandPanel.hpp"
#include "Build.hpp"
#include "Standards.hpp"

#include <QMenu>
#include "Names.hpp"
#include <Standard_Failure.hxx>
#include <gp_Trsf.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <Standard_ErrorHandler.hxx>
#include <cstdio>
#include <functional>

#include "Icons.hpp"
#include "Refs.hpp"
#include "Units.hpp"
#include "commands/Frames.hpp"
#include "commands/PartPicks.hpp"
#include "Theme.hpp"
#include "Timeline.hpp"
#include "Viewport.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QScrollArea>
#include <QScrollBar>
#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QToolButton>
#include <QPainter>
#include <QPixmap>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace {

bool numeric(cmd::Kind k) {
  return k == cmd::Kind::Position || k == cmd::Kind::Distance || k == cmd::Kind::Length ||
         k == cmd::Kind::Angle || k == cmd::Kind::Count || k == cmd::Kind::Ratio;
}

bool isLength(cmd::Kind k) {
  return k == cmd::Kind::Position || k == cmd::Kind::Distance || k == cmd::Kind::Length;
}

QString unitOf(cmd::Kind k) {
  if (k == cmd::Kind::Angle) return QString::fromUtf8("°");
  if (k == cmd::Kind::Count || k == cmd::Kind::Ratio) return QString();
  return units::name();
}

// Every input's value, kept on the feature as the command saw it, so an edit
// reopens on exactly what was chosen -- including inputs the feature stores
// some other way (an axis as a direction, a target as a prop).
void storeArgs(fc::Feature& f, const std::vector<cmd::Input>& inputs, const cmd::Args& a,
               const std::function<QString(const QString&)>& exprOf) {
  for (const auto& in : inputs) {
    const std::string key = "arg." + in.id.toStdString();
    switch (in.kind) {
      case cmd::Kind::Selection: f.props["pick." + in.id.toStdString()] = fc::encodeKeys(a.picks(in.id)); break;
      case cmd::Kind::Enum: f.props[key] = std::to_string(a.choice(in.id)); break;
      case cmd::Kind::Bool: f.props[key] = a.flag(in.id) ? "1" : "0"; break;
      case cmd::Kind::Text: f.props[key] = a.text(in.id).toStdString(); break;
      default: {
        // Where the feature has a parameter of this name holding this very
        // value, the parameter is the record: it is what Change Parameters
        // and expressions change, and a second copy here would go stale and
        // be put back by the next edit. A copy is kept only for what the
        // feature stores some other way.
        bool held = false;
        for (const auto& q : f.params)
          if (q.name == in.id.toStdString() &&
              std::fabs(q.value - a.number(in.id)) <= 1e-9 * std::max(1.0, std::fabs(q.value))) held = true;
        if (held) { f.props.erase(key); break; }
        char buf[64];
        std::snprintf(buf, sizeof buf, "%.17g", a.number(in.id));
        const QString e = exprOf(in.id);
        f.props[key] = std::string(buf) + (e.isEmpty() ? std::string() : "|" + e.toStdString());
        break;
      }
    }
  }
}

bool isBoolean(fc::FeatureKind k) {
  return k == fc::FeatureKind::Fuse || k == fc::FeatureKind::Cut || k == fc::FeatureKind::Intersect;
}

// A solid the kernel makes as TWO features when it is joined, cut or
// intersected: the solid, then the boolean that consumes it
// (Document::finishPrimitive).
bool comesWithBoolean(fc::FeatureKind k) {
  using K = fc::FeatureKind;
  return k == K::Box || k == K::Cylinder || k == K::Sphere || k == K::Torus || k == K::Cone ||
         k == K::Wedge || k == K::Coil;
}

std::string commandOf(const fc::Feature& f) {
  const auto it = f.props.find("cmd");
  return it == f.props.end() ? std::string() : it->second;
}

// The boolean that one command made together with `solid`: it consumes the
// solid and remembers the same command. (A Combine aimed at the solid later
// is another command's, and is left alone.)
fc::FeatureId booleanOf(const fc::Document& d, const fc::Feature& solid) {
  if (!comesWithBoolean(solid.kind) || commandOf(solid).empty()) return 0;
  for (const auto& g : d.features())
    if (isBoolean(g.kind) && fc::FeatureId(g.p("tool")) == solid.id && commandOf(g) == commandOf(solid)) return g.id;
  return 0;
}

QString format(double v) {
  // Enough figures to say the number: 0.03125 in is not "0.031".
  QString t = QString::number(v, 'f', 3);
  if (std::fabs(t.toDouble() - v) > 1e-9 * std::max(1.0, std::fabs(v))) return QString::number(v, 'g', 10);
  // "12.000" reads as noise; "12" and "12.5" are what a person would type.
  while (t.contains('.') && (t.endsWith('0') || t.endsWith('.'))) {
    const bool dot = t.endsWith('.');
    t.chop(1);
    if (dot) break;
  }
  return t;
}

QString describe(cmd::Accepts a) {
  QStringList parts;
  using A = cmd::Accepts;
  if (a == A::Any) return "anything";
  if (cmd::has(a, A::Profile))    parts << "a sketch profile";
  if (cmd::has(a, A::Sketch))     parts << "a sketch";
  if (cmd::has(a, A::PlanarFace) && !cmd::has(a, A::Face)) parts << "a flat face";
  if (cmd::has(a, A::Face))       parts << "a face";
  if (cmd::has(a, A::Edge))       parts << "an edge";
  if (cmd::has(a, A::Vertex))     parts << "a vertex";
  if (cmd::has(a, A::Plane))      parts << "a plane";
  if (cmd::has(a, A::Axis))       parts << "an axis";
  if (cmd::has(a, A::Point))      parts << "a point";
  if (cmd::has(a, A::SketchCurve)) parts << "a sketch curve or point";
  if (cmd::has(a, A::Body))       parts << "a body";
  if (cmd::has(a, A::FormVertex)) parts << "a cage vertex";
  if (cmd::has(a, A::FormEdge))   parts << "a cage edge";
  if (cmd::has(a, A::FormFace))   parts << "a cage face";
  if (cmd::has(a, A::MeshGroup))  parts << "a face group";
  return parts.isEmpty() ? QStringLiteral("geometry") : parts.join(" or ");
}

// The command that made a feature, for features that do not say.
QString defaultCommandFor(fc::FeatureKind k) {
  using K = fc::FeatureKind;
  switch (k) {
    case K::Box:         return "solid.box";
    case K::Cylinder:    return "solid.cylinder";
    case K::Sphere:      return "solid.sphere";
    case K::Torus:       return "solid.torus";
    case K::Cone:        return "solid.cone";
    case K::Wedge:       return "solid.wedge";
    case K::Coil:        return "solid.coil";
    case K::Pad:         return "solid.extrude";
    case K::Revolve:     return "solid.revolve";
    case K::FilletEdges: return "modify.fillet";
    case K::Chamfer:     return "modify.chamfer";
    case K::Shell:       return "modify.shell";
    case K::Hole:        return "modify.hole";
    case K::OffsetFace:  return "modify.offsetface";
    case K::Move:        return "modify.move";
    case K::Draft:       return "modify.draft";
    case K::Thicken:     return "modify.thicken";
    case K::LinearPattern:   return "modify.rectpattern";
    case K::CircularPattern: return "modify.circpattern";
    default: return {};
  }
}

// The colour a choice of the Result row wears, which is the colour its
// preview is drawn in (CommandPanel::previewTint()).
QString resultColour(const QString& name) {
  return name == "Cut"       ? QString(theme::dark() ? "#f0645c" : "#d32f2f")
       : name == "Intersect" ? QString(theme::dark() ? "#f2c230" : "#e0a800")
       : name == "Join"      ? QString(theme::dark() ? "#4ec98a" : "#1e9e57")
                             : QString(theme::kAccent);
}

// How a button stands, as the scenes read it: 1 under the mouse, 2 down,
// 4 on, 8 enabled, 16 holding the keyboard.
int standing(const QAbstractButton* b) {
  return (b->underMouse() ? 1 : 0) | (b->isDown() ? 2 : 0) | (b->isChecked() ? 4 : 0) |
         (b->isEnabled() ? 8 : 0) | (b->hasFocus() ? 16 : 0);
}

// Every field of the card is this tall: text fields, lists and pick rows.
constexpr int kFieldHeight = 30;
// A label wider than this has its field under it, at the card's full width.
constexpr int kLabelCap = 104;

// The four results as small line pictures, in one ink: a body by itself, two
// made one, one with the other taken out of it, and what the two share.
QPixmap resultPicture(const QString& name, const QColor& ink, qreal dpr) {
  const int size = 18;                      // drawn on a 16-unit grid
  QPixmap pm(QSize(size, size) * dpr);
  pm.setDevicePixelRatio(dpr);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing, true);
  p.scale(size / 16.0, size / 16.0);
  QPen pen(ink, 1.35, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  QColor faint = ink; faint.setAlphaF(0.45);
  QColor wash = ink;  wash.setAlphaF(0.30);
  QPainterPath a, b;
  a.addRoundedRect(QRectF(1.5, 1.5, 9, 9), 2, 2);
  b.addRoundedRect(QRectF(5.5, 5.5, 9, 9), 2, 2);
  p.setPen(pen);
  p.setBrush(Qt::NoBrush);
  if (name == "Join") {
    p.drawPath(a.united(b).simplified());
  } else if (name == "Cut") {
    p.setPen(QPen(faint, 1.2, Qt::DotLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPath(b);
    p.setPen(pen);
    p.drawPath(a.subtracted(b).simplified());
  } else if (name == "Intersect") {
    p.setPen(QPen(faint, 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPath(a);
    p.drawPath(b);
    p.setPen(pen);
    p.setBrush(wash);
    p.drawPath(a.intersected(b).simplified());
  } else {
    QPainterPath one;
    one.addRoundedRect(QRectF(2.5, 2.5, 11, 11), 2.5, 2.5);
    p.drawPath(one);
    p.drawLine(QPointF(8, 5.5), QPointF(8, 10.5));
    p.drawLine(QPointF(5.5, 8), QPointF(10.5, 8));
  }
  return pm;
}

}  // namespace

CommandPanel::CommandPanel(fc::Document& doc, Viewport* vp, QWidget* parent)
    : QWidget(parent), myDoc(doc), myVp(vp) {
  // A card floating over the canvas, at its right edge: the window places it
  // and gives it the height its rows need (wantedHeight()).
  setFixedWidth(310);
  setAttribute(Qt::WA_StyledBackground, true);
  setObjectName("commandPanel");
  // Every style sheet here is written from the theme's values, so each is set
  // through theme::sheet(), which writes it again when the mode changes.
  theme::sheet(this, [] {
    return QString(
        "#commandPanel { background:%1; border:1px solid %2; border-radius:14px; }"
        "QLabel { color:%3; font-size:13px; }"
        "QLineEdit { background:%4; color:%5; border:1px solid %6; border-radius:8px; padding:4px 9px; }"
        "QLineEdit:focus { border:2px solid %7; padding:3px 8px; }"
        "QLineEdit[number=\"true\"] { font-family:\"IBM Plex Mono\"; }"
        "QComboBox { background:%4; color:%5; border:1px solid %6; border-radius:8px; padding:4px 9px; }"
        "QComboBox:focus { border:2px solid %7; padding:3px 8px; }"
        "QCheckBox { color:%5; spacing:7px; }")
        .arg(theme::kSurface, theme::kLine, theme::kTextDim, theme::kField, theme::kText,
             theme::kBorder, theme::kAccent);
  });

  auto* col = new QVBoxLayout(this);
  // One rhythm: 12 round the sheet, 8 between rows.
  col->setContentsMargins(12, 12, 12, 12);
  col->setSpacing(8);

  // The heading is one line: the command's icon on a soft tile of the accent,
  // and its name. What the command does is the name's tool tip.
  auto* head = new QHBoxLayout();
  myIcon = new QLabel(this);
  myIcon->setFixedSize(28, 28);
  myIcon->setAlignment(Qt::AlignCenter);
  theme::sheet(myIcon, [] { return QString("background:%1; border-radius:8px;").arg(theme::kActive); });
  myTitle = new QLabel(this);
  theme::sheet(myTitle, [] { return QString("color:%1; font-size:15px; font-weight:600;").arg(theme::kText); });
  head->setSpacing(10);
  head->addWidget(myIcon);
  head->addWidget(myTitle, 1);
  col->addLayout(head);

  // The inputs scroll when a command has more of them than the window is
  // tall, and a row whose label and field will not fit side by side puts the
  // field under its label rather than off the panel's edge.
  auto* scroll = new QScrollArea(this);
  myScroll = scroll;
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setStyleSheet("QScrollArea { background: transparent; } QScrollArea > QWidget > QWidget { background: transparent; }");
  auto* host = new QWidget(scroll);
  myHost = host;
  host->setAttribute(Qt::WA_TranslucentBackground, true);
  myForm = new QFormLayout(host);
  myForm->setContentsMargins(0, 0, 0, 0);
  myForm->setHorizontalSpacing(10);
  myForm->setVerticalSpacing(8);
  myForm->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  myForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
  myForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  scroll->setWidget(host);
  col->addWidget(scroll, 1);

  // The rows a command seldom needs, folded away until this is pressed.
  myMore = new QPushButton(this);
  myMore->setCursor(Qt::PointingHandCursor);
  myMore->setFocusPolicy(Qt::NoFocus);
  myMore->setFixedHeight(22);
  theme::sheet(myMore, [] {
    return QString("QPushButton { background:transparent; color:%1; border:none;"
                   " padding:0 2px; text-align:left; font-size:12px; }"
                   "QPushButton:hover { color:%2; }")
        .arg(theme::kTextDim, theme::kText);
  });
  connect(myMore, &QPushButton::clicked, this, [this] { setMoreOpen(!myMoreOpen); });
  myMore->hide();
  col->addWidget(myMore);

  myErrorLabel = new QLabel(this);
  myErrorLabel->setWordWrap(true);
  theme::sheet(myErrorLabel, [] { return QString("color:%1; font-size:12px;").arg(theme::kWarn); });
  myErrorLabel->hide();                 // takes room only while it says something
  col->addWidget(myErrorLabel);

  auto* foot = new QHBoxLayout();
  foot->setSpacing(8);
  // Two equal halves. The key each has is its tool tip.
  myCancel = new QPushButton("Cancel", this);
  myOk = new QPushButton("OK", this);
  myCancel->setToolTip("Esc");
  myOk->setToolTip("Enter");
  myCancel->setFixedHeight(kFieldHeight);
  myOk->setFixedHeight(kFieldHeight);
  myOk->setDefault(true);
  // Both buttons start from the same sheet; OK adds the accent to it.
  auto btn = [] {
    return QString(
        "QPushButton { background:%1; color:%2; border:1px solid %3; border-radius:8px; padding:0 18px; }"
        "QPushButton:hover { background:%4; }"
        "QPushButton:pressed { background:%5; }"
        "QPushButton:disabled { color:%6; }")
        .arg(theme::kRaised, theme::kText, theme::kBorder, theme::kHover, theme::kPressed,
             theme::kTextFaint);
  };
  theme::sheet(myCancel, btn);
  theme::sheet(myOk, [btn] {
    return btn() + QString(
        "QPushButton { background:%1; border:1px solid %1; color:white; font-weight:600; }"
        "QPushButton:hover { background:%2; }"
        "QPushButton:disabled { background:%3; border:1px solid %4; color:%5; }")
        .arg(theme::kAccentDim, theme::kAccent, theme::kRaised, theme::kBorder, theme::kTextFaint);
  });
  foot->addWidget(myCancel, 1);
  foot->addWidget(myOk, 1);
  col->addLayout(foot);

  connect(myOk, &QPushButton::clicked, this, [this] { accept(); });
  connect(myCancel, &QPushButton::clicked, this, [this] { cancel(); });

  // Typing previews after a short pause, so a number mid-way through being
  // typed does not rebuild the model once per keystroke.
  myTimer = new QTimer(this);
  myTimer->setSingleShot(true);
  myTimer->setInterval(70);
  connect(myTimer, &QTimer::timeout, this, [this] { refresh(); });
  connect(myVp, &Viewport::handleDragged, this,
          [this](int i, double v, bool done) { onHandle(i, v, done); });

  // What a running command has made from the theme's values and is not a
  // sheet of its own: the picture of its icon, each row's outline (a pick row
  // in focus, a value that cannot be read), and the colour its preview wears
  // on the canvas. Made again when the mode changes, with the command still
  // running and its values and picks untouched.
  theme::follow(this, [this] {
    if (!myIconName.isEmpty()) {
      myIcon->setPixmap(icons::get(myIconName, 32).pixmap(18, 18));
      myIconSource = qml::keepPixmap("command", myIcon->pixmap());
    }
    for (auto& r : myRows) restyle(r);
    if (running()) {
      myVp->setGhostTint(previewTint());
      myVp->recolourGhost();
    }
  });
  hide();
}

// The preview wears the colour of what the command will do to the model: a
// cut is red, an intersection yellow, a join green, and a new body (or a
// command with no such choice) the accent blue, which is what an invalid
// colour asks the canvas for.
QColor CommandPanel::previewTint() const {
  QColor tint;
  const bool dk = theme::dark();
  // A hollow is previewed as the hollowed part alone (Viewport::setGhostResultOnly).
  myVp->setGhostResultOnly(myHandleDef && myHandleDef->id == "modify.shell");
  for (const Row& r : myRows) {
    if (r.in.kind != cmd::Kind::Enum || r.in.label != "Operation") continue;
    const QString op = r.in.options.value(myArgs.choice(r.in.id));
    if (op == "Cut")            tint = QColor(dk ? "#f0645c" : "#d32f2f");
    else if (op == "Intersect") tint = QColor(dk ? "#f2c230" : "#e0a800");
    else if (op == "Join")      tint = QColor(dk ? "#4ec98a" : "#1e9e57");
    // A cut is shown by what it takes away.
    myVp->setGhostCuts(op == "Cut");
    return tint;
  }
  myVp->setGhostCuts(false);
  return tint;
}

int CommandPanel::wantedHeight() const {
  // Everything but the rows, plus the rows at their full height: the card is
  // as tall as the command needs, and the rows scroll only when the window is
  // too short for that.
  const int chrome = sizeHint().height() - myScroll->sizeHint().height();
  const int w = width() - 24;      // the card's own width less its margins: the rows' column
  // The rows: each is one line (a long label and its field are one row here,
  // two lines tall by themselves).
  const int rows = myHost->sizeHint().height();
  // Everything else in the card, measured piece by piece (what is hidden
  // takes no room): its title, hint, message and buttons, and the gaps.
  int fixed = 0, shown = 0;
  if (QLayout* l = layout()) {
    for (int i = 0; i < l->count(); ++i) {
      QLayoutItem* it = l->itemAt(i);
      if (!it || it->isEmpty()) continue;
      ++shown;
      if (it->widget() == myScroll) continue;
      QWidget* wd = it->widget();
      fixed += wd && wd->hasHeightForWidth() ? wd->heightForWidth(w) : it->sizeHint().height();
    }
    const QMargins m = l->contentsMargins();
    fixed += m.top() + m.bottom() + std::max(0, shown - 1) * l->spacing();
  } else {
    fixed = chrome;
  }
  return fixed + rows;
}

void CommandPanel::updateHandles() {
  std::vector<Viewport::HandleSpec> out;
  myHandleOf.clear();
  if (myHandleDef && running()) {
    for (std::size_t i = 0; i < myHandleDef->manips.size(); ++i) {
      const cmd::Manipulator& m = myHandleDef->manips[i];
      const Row* r = row(m.input);
      if (!r || !m.frame) continue;
      Viewport::HandleSpec h;
      h.type = m.type;
      if (!m.frame(myDoc, myBase, myArgs, h.frame)) continue;
      h.value = myArgs.number(m.input);
      h.text = (r->line ? r->line->text() : QString()) + (r->in.kind == cmd::Kind::Angle
                                                             ? QString::fromUtf8("\u00B0")
                                                             : units::suffix());
      // Out of range, the handle stays: it is what the value is brought back
      // into range with. It is drawn as a warning, not taken away.
      h.failed = myBuildFailed;
      out.push_back(h);
      myHandleOf.push_back(int(i));
    }
  }
  myVp->setHandles(std::move(out));
}

// A handle was dragged: the value goes into the input exactly as if it had
// been typed there, and the preview follows.
void CommandPanel::onHandle(int index, double value, bool finished) {
  if (!myHandleDef || !running()) return;
  // By the manipulator the handle was put up for, not by counting the frames
  // that can be worked out now: one that comes or goes while another is being
  // dragged sent the drag to the wrong input.
  if (index < 0 || index >= int(myHandleOf.size())) return;
  const int which = myHandleOf[std::size_t(index)];
  if (which < 0 || which >= int(myHandleDef->manips.size())) return;
  Row* r = row(myHandleDef->manips[std::size_t(which)].input);
  if (!r) return;
  double shown = r->in.kind == cmd::Kind::Angle ? value * 180.0 / M_PI
               : isLength(r->in.kind) ? units::show(value) : value;
  // A length cannot go through zero; a distance can, which flips it.
  if (r->in.kind == cmd::Kind::Length) shown = std::max(shown, 0.01);
  if (r->line) r->line->setText(format(shown));
  r->untouched = false;                 // dragged: it is the user's value now
  readRow(*r);
  restyle(*r);
  if (finished) {
    // The drag is over: the real thing, worked out in full. What was on
    // show while dragging stays up until that is ready to take its place --
    // taken away first, the model as it was came back for as long as the
    // working out took.
    myVp->setGhostQuick(false);
    refresh();
    myVp->setDraft(TopoDS_Shape());
    return;
  }
  // The figure by the arrow keeps up with the drag; the model follows when
  // the cursor rests. (Only the figure: where the arrow stands is not worked
  // out again at every move of the mouse.)
  myVp->setHandleText(index, (r->line ? r->line->text() : QString()) +
                                 (r->in.kind == cmd::Kind::Angle ? QString::fromUtf8("°") : units::suffix()));
  // The piece being pulled out follows the cursor at once. A command that
  // has no such piece shows its result instead, when the cursor rests, and
  // without working out what changed.
  if (showDraft(which)) { myTimer->stop(); return; }
  myVp->setGhostQuick(true);
  myTimer->setInterval(30);
  myTimer->start();
}

bool CommandPanel::showDraft(int which) {
  if (!myHandleDef || which < 0 || which >= int(myHandleDef->manips.size())) return false;
  const cmd::Manipulator& m = myHandleDef->manips[std::size_t(which)];
  if (m.type != cmd::Manipulator::Type::Linear || !m.frame) return false;
  cmd::Frame f;
  if (!m.frame(myDoc, myBase, myArgs, f)) return false;
  // The faces it grows from: the profiles or flat faces that were picked.
  const std::string picked = pickedNow();
  if (picked != myDraftFor) {
    myDraftFor = picked;
    myDraftFaces.clear();
    using A = cmd::Accepts;
    for (const Row& r : myRows) {
      if (r.in.kind != cmd::Kind::Selection || (r.in.when && !r.in.when(myArgs))) continue;
      if (!cmd::has(r.in.accepts, A::Profile) && !cmd::has(r.in.accepts, A::PlanarFace)) continue;
      myDraftFaces = cmd::frames::pickedFaces(myDoc, myBase, myArgs.picks(r.in.id));
      if (!myDraftFaces.empty()) break;
    }
  }
  if (myDraftFaces.empty()) return false;
  const double v = myArgs.number(m.input);
  // An arrow that stands at half the distance belongs to something that
  // grows both ways from where it was picked.
  const bool both = std::abs(f.scale - 0.5) < 1e-9;
  const double from = both ? -v / 2 : 0, length = both ? v : v * (f.scale > 0 ? f.scale : 1.0);
  if (std::abs(length) < 1e-6) { myVp->setDraft(TopoDS_Shape()); return true; }
  try {
    OCC_CATCH_SIGNALS
    BRep_Builder bb;
    TopoDS_Compound all;
    bb.MakeCompound(all);
    const gp_Vec way(f.dir);
    for (const TopoDS_Face& face : myDraftFaces) {
      TopoDS_Shape start = face;
      if (std::abs(from) > 1e-9) {
        gp_Trsf move;
        move.SetTranslation(way * from);
        start = face.Moved(TopLoc_Location(move));
      }
      BRepPrimAPI_MakePrism prism(start, way * length);
      if (prism.IsDone()) bb.Add(all, prism.Shape());
    }
    myVp->setDraft(all, previewTint());
  } catch (const Standard_Failure&) {
    return false;
  }
  emit changed();
  return true;
}

CommandPanel::~CommandPanel() {
  if (myDoc.previewing()) myDoc.endPreview();
}

QString CommandPanel::title() const { return myTitle->text(); }

CommandPanel::Row* CommandPanel::row(const QString& id) {
  for (auto& r : myRows) if (r.in.id == id) return &r;
  return nullptr;
}
const CommandPanel::Row* CommandPanel::row(const QString& id) const {
  for (const auto& r : myRows) if (r.in.id == id) return &r;
  return nullptr;
}

QStringList CommandPanel::inputIds() const {
  QStringList out;
  for (const auto& r : myRows) out << r.in.id;
  return out;
}

void CommandPanel::clearRows() {
  while (myForm->rowCount() > 0) myForm->removeRow(0);
  myRows.clear();
  myArgs = cmd::Args();
  myFocus.clear();
}

void CommandPanel::build(const QString& title, const QString& icon,
                         std::vector<cmd::Input> inputs) {
  myBuilding = true;
  clearRows();
  myTitle->setText(shownName(title));
  myTitle->setToolTip(QString());
  // A pixmap out of the icon is a picture in the colours of the moment: the
  // name is kept so it can be taken again when the mode changes.
  myIconName = icon;
  myIcon->setPixmap(icons::get(icon, 32).pixmap(18, 18));
  myIconSource = qml::keepPixmap("command", myIcon->pixmap());
  myErrorLabel->clear();
  myErrorLabel->hide();

  // A row of the card: its label beside its field. A label too long for the
  // labels' column has the field under it instead, at the card's full width,
  // so no label is ever cut short and one long label does not squeeze every
  // field. (Measured in the type the card is drawn in.)
  QFont labelFont = font();
  labelFont.setPixelSize(13);
  const QFontMetrics labelFm(labelFont);
  const auto addRow = [&](Row& r, const QString& text, QWidget* field) {
    r.label = new QLabel(text, this);
    r.label->setMinimumWidth(labelFm.horizontalAdvance(text) + 2);
    if (labelFm.horizontalAdvance(text) <= kLabelCap) { myForm->addRow(r.label, field); return; }
    auto* both = new QWidget(this);
    auto* lay = new QVBoxLayout(both);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(4);
    lay->addWidget(r.label);
    lay->addWidget(field);
    r.widget = both;
    myForm->addRow(both);
  };

  for (const cmd::Input& in : inputs) {
    Row r;
    r.in = in;
    if (numeric(in.kind)) {
      auto* box = new QWidget(this);
      auto* lay = new QHBoxLayout(box);
      lay->setContentsMargins(0, 0, 0, 0);
      lay->setSpacing(6);
      r.line = new QLineEdit(format(isLength(in.kind) ? units::show(in.number) : in.number), box);
      r.seeded = true;
      r.seededText = r.line->text();
      // A default angle is written in degrees; the value behind it is radians.
      r.seededValue = in.kind == cmd::Kind::Angle ? in.number * M_PI / 180.0 : in.number;
      r.line->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
      r.line->setProperty("number", true);      // set in the figures' own type (the card's sheet)
      r.line->setFixedHeight(kFieldHeight);
      r.line->setToolTip("A number, or an expression: 12, thickness * 2, d1 / 2 + 5");
      lay->addWidget(r.line, 1);
      // The unit sits INSIDE the field, at its right end: one box, a number
      // and what it is a number of.
      auto* unit = new QLabel(unitOf(in.kind), r.line);
      unit->setAttribute(Qt::WA_TransparentForMouseEvents, true);
      theme::sheet(unit, [] {
        return QString("background:transparent; border:none; color:%1; font-size:12px;").arg(theme::kTextDim);
      });
      r.unit = unit;
      auto* inside = new QHBoxLayout(r.line);
      inside->setContentsMargins(0, 0, 9, 0);
      inside->addStretch(1);
      inside->addWidget(unit);
      r.line->setTextMargins(0, 0, 30, 0);
      r.widget = box;
      const QString id = in.id;
      if (const QString group = standards::groupFor(in.label); isLength(in.kind) && !standards::sizes(group).empty()) {
        // The real sizes this could be (Standards.hpp), one press away.
        auto* pick = new QToolButton(box);
        pick->setText(QString::fromUtf8("\u25BE"));
        pick->setToolTip("Standard sizes");
        pick->setCursor(Qt::PointingHandCursor);
        pick->setFocusPolicy(Qt::NoFocus);
        pick->setPopupMode(QToolButton::InstantPopup);
        pick->setFixedHeight(kFieldHeight);
        r.sizes = pick;
        theme::sheet(pick, [] {
          return QString("QToolButton { background:%1; color:%2; border:1px solid %3; border-radius:8px; padding:5px 7px; }"
                         "QToolButton:hover { border-color:%4; } QToolButton::menu-indicator { image:none; }")
              .arg(theme::kField, theme::kTextDim, theme::kBorder, theme::kBorderHi);
        });
        auto* menu = new QMenu(pick);
        pick->setMenu(menu);
        connect(menu, &QMenu::aboutToShow, this, [this, menu, group, id] {
          menu->clear();
          for (const standards::Size& s : standards::sizes(group)) {
            const QString shown = format(units::show(s.mm));
            QAction* a = menu->addAction(s.name == shown ? shown : s.name + "    " + shown);
            connect(a, &QAction::triggered, this, [this, id, shown] { setText(id, shown); });
          }
        });
        lay->addWidget(pick);
      }
      // (Typing goes on while a rebuild runs in the background -- the field is
      // marked as one that may be typed into then -- but what is typed is
      // read, against the design's names, only once that is over.)
      connect(r.line, &QLineEdit::textEdited, this, [this, id] { build::whenIdle(this, [this, id] {
        if (Row* rr = row(id)) { rr->untouched = false; readRow(*rr); restyle(*rr); }
        schedule();
      }); });
      connect(r.line, &QLineEdit::returnPressed, this, [this] { accept(); });
      r.line->setProperty("buildTyping", true);
      r.line->setProperty("row", in.id);
      r.line->installEventFilter(this);
      addRow(r, in.label, box);
    } else if (in.kind == cmd::Kind::Enum) {
      r.combo = new QComboBox(this);
      r.combo->addItems(in.options);
      const int i = in.text.isEmpty() ? 0 : std::max(0, int(in.options.indexOf(in.text)));
      r.combo->setCurrentIndex(i);
      r.combo->setFixedHeight(kFieldHeight);
      r.widget = r.combo;
      connect(r.combo, &QComboBox::currentIndexChanged, this, [this, id = in.id] {
        for (auto& rr : myRows) readRow(rr);
        if (!myBuilding) syncArgs(id);
        refresh();
      });
      if (in.label == "Operation") {
        // What the command does to the model is not one of a list: it is
        // one slim control of four segments across the card, each a small
        // picture; the chosen one wears the colour its preview is drawn in.
        // Its name is its tool tip. (The list stays behind them, unseen, as
        // the value.)
        auto* box = new QWidget(this);
        auto* lay = new QHBoxLayout(box);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->setSpacing(0);
        box->setFixedHeight(28);
        QComboBox* combo = r.combo;
        combo->setParent(box);              // goes when the row goes
        combo->hide();
        std::vector<QToolButton*> buttons;
        for (int k = 0; k < in.options.size(); ++k) {
          const QString name = in.options[k];
          const QString colour = resultColour(name);
          auto* b = new QToolButton(box);
          b->setProperty("result", name);
          b->setToolTip(name);
          b->setCheckable(true);
          b->setChecked(k == i);
          b->setFocusPolicy(Qt::NoFocus);
          b->setCursor(Qt::PointingHandCursor);
          b->setToolButtonStyle(Qt::ToolButtonIconOnly);
          b->setIcon(QIcon(resultPicture(name, QColor(colour), devicePixelRatioF())));
          b->setIconSize(QSize(18, 18));
          b->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
          b->setFixedHeight(28);
          b->setStyleSheet(QString(
              "QToolButton { background:%1; border:1px solid %2; border-radius:0; }"
              "QToolButton:hover { border-color:%3; }"
              "QToolButton:checked { border:1px solid %4; }")
              .arg(theme::kField, theme::kBorder, theme::kBorderHi, colour));
          connect(b, &QToolButton::clicked, combo, [combo, k] { combo->setCurrentIndex(k); });
          lay->addWidget(b, 1);
          buttons.push_back(b);
        }
        connect(combo, &QComboBox::currentIndexChanged, box, [buttons](int at) {
          for (int k = 0; k < int(buttons.size()); ++k) buttons[std::size_t(k)]->setChecked(k == at);
        });
        r.ops = buttons;
        r.widget = box;
        myForm->addRow(box);                  // no label: the whole width of the card
        myRows.push_back(r);
        continue;
      }
      addRow(r, in.label, r.combo);
    } else if (in.kind == cmd::Kind::Bool) {
      r.check = new QCheckBox(in.label, this);
      r.check->setChecked(in.flag);
      r.widget = r.check;
      connect(r.check, &QCheckBox::toggled, this, [this] {
        for (auto& rr : myRows) readRow(rr);
        refresh();
      });
      myForm->addRow(QString(), r.check);
    } else if (in.kind == cmd::Kind::Selection) {
      auto* box = new QWidget(this);
      auto* lay = new QHBoxLayout(box);
      lay->setContentsMargins(0, 0, 0, 0);
      lay->setSpacing(4);
      r.pick = new QPushButton(box);
      r.pick->setCursor(Qt::PointingHandCursor);
      r.pick->setFixedHeight(kFieldHeight);
      lay->addWidget(r.pick, 1);
      // The x that empties it is inside the row, at its right end.
      auto* clear = new QToolButton(r.pick);
      r.clear = clear;
      auto* inside = new QHBoxLayout(r.pick);
      inside->setContentsMargins(0, 0, 6, 0);
      inside->addStretch(1);
      inside->addWidget(clear);
      clear->setText(QString::fromUtf8("×"));
      clear->setToolTip("Clear this selection");
      clear->setCursor(Qt::PointingHandCursor);
      theme::sheet(clear, [] {
        return QString("QToolButton { background:transparent; color:%1; border:none; font-size:16px; padding:0 4px; }"
                       "QToolButton:hover { color:%2; }")
            .arg(theme::kTextDim, theme::kText);
      });
      r.widget = box;
      const QString id = in.id;
      connect(r.pick, &QPushButton::clicked, this, [this, id] { setFocusRow(id); });
      connect(clear, &QToolButton::clicked, this, [this, id] {
        myArgs.setPicks(id, {});
        setFocusRow(id);
        refresh();
      });
      addRow(r, in.label, box);
    } else {
      r.line = new QLineEdit(in.text, this);
      r.line->setFixedHeight(kFieldHeight);
      r.widget = r.line;
      connect(r.line, &QLineEdit::textEdited, this, [this] { build::whenIdle(this, [this] {
        for (auto& rr : myRows) readRow(rr);
        schedule();
      }); });
      r.line->setProperty("buildTyping", true);
      addRow(r, in.label, r.line);
    }
    myRows.push_back(r);
  }
  for (auto& r : myRows) { readRow(r); restyle(r); }
  myBuilding = false;
}

void CommandPanel::readRow(Row& r) {
  const cmd::Input& in = r.in;
  if (numeric(in.kind) && r.line) {
    const std::string text = r.line->text().trimmed().toStdString();
    double v = 0;
    r.bad = false;
    r.expr.clear();
    if (r.seeded && r.line->text() == r.seededText) {
      // As it was filled in: the value is the stored one, to every digit.
      myArgs.setNumber(in.id, in.kind == cmd::Kind::Count ? std::round(r.seededValue) : r.seededValue);
      return;
    }
    if (fc::sketch::isPlainNumber(text, v)) {
      // a plain number, in the design's unit when it is a length
      if (isLength(in.kind)) v = units::take(v);
    } else if (fc::sketch::evalExpression(text, myDoc.variables(), v, nullptr, isLength(in.kind),
                                          &myDoc.angleVariables())) {
      r.expr = QString::fromStdString(text);
    } else {
      r.bad = true;
      return;                         // keep the last value that made sense
    }
    if (in.kind == cmd::Kind::Angle) v *= M_PI / 180.0;
    if (in.kind == cmd::Kind::Count) v = std::round(v);
    myArgs.setNumber(in.id, v);
  } else if (r.combo) {
    myArgs.setChoice(in.id, r.combo->currentIndex());
  } else if (r.check) {
    myArgs.setFlag(in.id, r.check->isChecked());
  } else if (r.line) {
    myArgs.setText(in.id, r.line->text());
  }
}

// Inputs that say one thing two ways are brought into step by the command
// (cmd::Def::sync), and the lists then show what it settled on.
void CommandPanel::syncArgs(const QString& changed) {
  const cmd::Def* d = myDef ? myDef : myHandleDef;
  if (!d || !d->sync) return;
  d->sync(myArgs, changed);
  // (All of what it settled on is taken down first: a list that changes has
  // every list read again, the ones not yet changed among them.)
  std::vector<std::pair<QComboBox*, int>> put;
  for (Row& r : myRows)
    if (r.combo && r.combo->currentIndex() != myArgs.choice(r.in.id)) put.emplace_back(r.combo, myArgs.choice(r.in.id));
  const bool was = myBuilding;
  myBuilding = true;                    // putting them in the lists is not another change
  for (auto& [combo, index] : put) combo->setCurrentIndex(index);
  myBuilding = was;
}

void CommandPanel::restyle(Row& r) {
  if (r.line && numeric(r.in.kind)) {
    r.line->setStyleSheet(r.bad ? QString("border:1px solid %1;").arg(theme::kError)
                          : !r.expr.isEmpty() ? QString("color:%1;").arg(theme::sketchProjected().name()) : QString());
  }
  if (r.pick) {
    const int n = int(myArgs.picks(r.in.id).size());
    const bool focus = myFocus == r.in.id;
    // How many it holds, or that it is waiting; what it takes is its tool tip.
    r.pick->setText(n ? QString::number(n) : QString("Pick"));
    r.pick->setToolTip(describe(r.in.accepts));
    r.pick->setStyleSheet(QString(
        "QPushButton { text-align:left; padding:0 10px; border-radius:8px; color:%1;"
        "              background:%2; border:%3px solid %4; }"
        "QPushButton:hover { border-color:%5; }")
        .arg(n ? theme::kText : theme::kTextDim, focus ? theme::kActive : theme::kField)
        .arg(focus ? 2 : 1)
        .arg(focus ? theme::kAccent : theme::kBorder, theme::kAccentHi));
  }
}

bool CommandPanel::accepts(const cmd::Input& in, const fc::ElementKey& k) const {
  using A = cmd::Accepts;
  if (refs::isProfile(k)) return cmd::has(in.accepts, A::Profile);
  if (refs::isText(k))    return cmd::has(in.accepts, A::Text);
  if (refs::isSketch(k))  return cmd::has(in.accepts, A::Sketch);
  if (refs::isPlane(k))   return cmd::has(in.accepts, A::Plane);
  if (refs::isForm(k))
    return cmd::has(in.accepts, k.kind == fc::Kind::Vertex ? A::FormVertex : k.kind == fc::Kind::Edge ? A::FormEdge : A::FormFace);
  if (refs::isCurve(k))   return cmd::has(in.accepts, A::SketchCurve);
  if (refs::isAxis(k))    return cmd::has(in.accepts, A::Axis);
  if (refs::isPoint(k))   return cmd::has(in.accepts, A::Point);
  if (refs::isBody(k))    return cmd::has(in.accepts, A::Body);
  if (refs::isMeshGroup(k)) return cmd::has(in.accepts, A::MeshGroup);
  if (k.kind == fc::Kind::Face)
    return cmd::has(in.accepts, A::Face) || cmd::has(in.accepts, A::PlanarFace);
  if (k.kind == fc::Kind::Edge)   return cmd::has(in.accepts, A::Edge);
  if (k.kind == fc::Kind::Vertex) return cmd::has(in.accepts, A::Vertex);
  return false;
}

void CommandPanel::setFocusRow(const QString& id) {
  myFocus = id;
  const Row* r = row(id);
  if (r && r->in.kind == cmd::Kind::Selection) {
    // The cursor finds only what this input can use, and the canvas shows
    // what it already holds.
    myVp->setAccepts(linkable(r->in) ? r->in.accepts | cmd::Accepts::Edge : r->in.accepts);
    myVp->showSelection(myArgs.picks(id));
    // What can be hidden behind something else can be reached by holding
    // the button down: said here, where it is needed, or nobody finds it.
    using A = cmd::Accepts;
    const bool canHide = cmd::has(r->in.accepts, A::Face) || cmd::has(r->in.accepts, A::PlanarFace) ||
                         cmd::has(r->in.accepts, A::Edge) || cmd::has(r->in.accepts, A::Vertex) ||
                         cmd::has(r->in.accepts, A::Body) || cmd::has(r->in.accepts, A::Profile);
    // A few words: the row, what it takes, and the gesture nobody would guess.
    const QString dot = QString::fromUtf8("  \u00B7  ");
    myVp->setHint(QString("%1: %2%3").arg(r->in.label, describe(r->in.accepts),
                      canHide ? dot + "hold: behind" : QString()));
  } else {
    myVp->setAccepts(cmd::Accepts::None);
    myVp->showSelection({});
    myVp->setHint(QString());
  }
  for (auto& rr : myRows) restyle(rr);
}

void CommandPanel::advanceFocus() {
  // To the next selection input that still wants something; otherwise stay.
  bool past = false;
  for (const auto& r : myRows) {
    if (r.in.id == myFocus) { past = true; continue; }
    if (!past || r.in.kind != cmd::Kind::Selection || (r.in.when && !r.in.when(myArgs)) || (r.extra && !myMoreOpen)) continue;
    if (int(myArgs.picks(r.in.id).size()) < std::max(1, r.in.minCount)) { setFocusRow(r.in.id); return; }
  }
}

bool CommandPanel::eventFilter(QObject* o, QEvent* e) {
  // The number row last typed in is the one a click on the model fills.
  if (e->type() == QEvent::FocusIn && o->property("row").isValid()) myLinkRow = o->property("row").toString();
  return QWidget::eventFilter(o, e);
}

// A row that takes no edges of its own leaves them free to be clicked for
// their size.
bool CommandPanel::linkable(const cmd::Input& in) const {
  // (Only beside rows that pick faces or profiles of the model. A row that
  // takes whole bodies, or the cage of a form, finds them through whatever is
  // under the cursor: edges let in there would be found instead.)
  using A = cmd::Accepts;
  const bool model = cmd::has(in.accepts, A::Profile) || cmd::has(in.accepts, A::PlanarFace) || cmd::has(in.accepts, A::Face);
  const bool other = cmd::has(in.accepts, A::Body) || cmd::has(in.accepts, A::FormVertex) || cmd::has(in.accepts, A::FormEdge) ||
                     cmd::has(in.accepts, A::FormFace);
  return bool(myLinkFor) && model && !other && !cmd::has(in.accepts, A::Edge);
}

bool CommandPanel::startLike(fc::FeatureId id) {
  const fc::Feature* f = myDoc.feature(id);
  if (!f) return false;
  const auto it = f->props.find("cmd");
  const cmd::Def* d = it == f->props.end() ? nullptr : cmd::Registry::instance().find(QString::fromStdString(it->second));
  if (!d || !d->build) return false;
  const fc::Feature like = *f;
  start(*d);
  // The values are the step's; what it is made on is what is selected now.
  std::vector<std::pair<QString, std::vector<fc::ElementKey>>> picks;
  for (const Row& r : myRows) if (r.in.kind == cmd::Kind::Selection) picks.emplace_back(r.in.id, myArgs.picks(r.in.id));
  myBuilding = true;
  seedFromFeature(like);
  for (auto& [row, keys] : picks) myArgs.setPicks(row, keys);
  myBuilding = false;
  syncArgs(QString());
  for (auto& r : myRows) { if (r.in.kind != cmd::Kind::Selection) readRow(r); r.untouched = false; restyle(r); }
  refresh();
  if (myPreviewOk) accept();
  return true;
}

void CommandPanel::onPick(bool hit, const fc::ElementKey& k, Qt::KeyboardModifiers) {
  // An edge no row here takes, clicked while a number is being given: its
  // size goes into that number -- by name where it has one, so the two stay
  // equal.
  if (hit && myLinkFor && refs::isCell(k) && k.kind == fc::Kind::Edge) {
    bool taken = false;
    for (const Row& rr : myRows)
      if (rr.in.kind == cmd::Kind::Selection && (!rr.in.when || rr.in.when(myArgs)) && accepts(rr.in, k)) taken = true;
    if (!taken) {
      Row* to = row(myLinkRow);
      if (!to || !to->line || !numeric(to->in.kind) || !isLength(to->in.kind))
        for (auto& rr : myRows) if (isLength(rr.in.kind) && rr.line && (!rr.in.when || rr.in.when(myArgs))) { to = &rr; break; }
      const QString text = myLinkFor(k);
      if (to && to->line && !text.isEmpty()) { setText(to->in.id, text); to->line->setFocus(); to->line->selectAll(); }
      return;
    }
  }
  Row* r = row(myFocus);
  if (!r || r->in.kind != cmd::Kind::Selection) {
    // No row is waiting: a click on something a row could take goes to the
    // first row that can.
    if (!hit) return;
    for (auto& rr : myRows)
      if (rr.in.kind == cmd::Kind::Selection && (!rr.in.when || rr.in.when(myArgs)) && accepts(rr.in, k) && !(rr.extra && !myMoreOpen)) {
        setFocusRow(rr.in.id); r = row(myFocus); break;
      }
    if (!r) return;
  }
  if (!hit) return;
  // (Where on the model the click landed: a fit's reference is a place on
  // what was picked, said by where it was clicked.)
  cmd::parts::notePick(k, myVp->hoverPointModelled());
  if (!accepts(r->in, k)) {
    myErrorLabel->setText(QString("%1: %2").arg(r->in.label, describe(r->in.accepts)));
    myErrorLabel->show();
    emit changed();
    return;
  }
  std::vector<fc::ElementKey> picks = myArgs.picks(r->in.id);
  auto it = std::find(picks.begin(), picks.end(), k);
  // A letter of a text that is picked whole: the letter is lit with the rest
  // of it, and a click on what is lit takes it back -- the whole text.
  fc::ElementKey whole;
  const auto asText = it == picks.end() && refs::isProfile(k) && myVp->painter().textOf(k, whole)
                          ? std::find(picks.begin(), picks.end(), whole) : picks.end();
  if (asText != picks.end()) picks.erase(asText);
  else if (it != picks.end()) picks.erase(it);       // clicking it again removes it
  else if (r->in.maxCount == 1) picks = {k};         // a single pick is replaced
  else if (r->in.maxCount > 0 && int(picks.size()) >= r->in.maxCount) return;
  else picks.push_back(k);
  myArgs.setPicks(r->in.id, picks);
  if (!picks.empty()) unfold(r->in.id);
  myVp->showSelection(picks);
  restyle(*r);
  if (r->in.maxCount > 0 && int(picks.size()) >= r->in.maxCount) advanceFocus();
  refresh();
}

QString CommandPanel::validate() {
  for (const auto& r : myRows) {
    const cmd::Input& in = r.in;
    if (r.bad) return QString("%1: not a number").arg(in.label);
    if (in.optional) continue;
    if (in.kind == cmd::Kind::Selection) {
      const int n = int(myArgs.picks(in.id).size());
      if (n < in.minCount)
        return QString("%1: pick %2").arg(in.label, describe(in.accepts));
    } else if (in.kind == cmd::Kind::Length) {
      if (myArgs.number(in.id) <= 1e-9) return QString("%1: above 0").arg(in.label);
    } else if (in.kind == cmd::Kind::Count) {
      if (myArgs.number(in.id) < 1) return QString("%1: at least 1").arg(in.label);
    }
  }
  return {};
}

void CommandPanel::schedule() { if (!myBuilding) myTimer->start(); }

bool CommandPanel::previewWith(const std::function<void()>& more) {
  if (!running() || !myPreviewOk || myBuilding || build::busy()) return false;
  QString why;
  bool built = true;
  const fc::RecomputeReport rep = myDoc.beginPreview([&] {
    built = apply(why);
    if (built && more) more();
  });
  myVp->showPlacements();
  return built && rep.ok;
}

void CommandPanel::flush() {
  if (myTimer->isActive()) { myTimer->stop(); refresh(); }
}

bool CommandPanel::apply(QString& why) {
  // A command's build calls into OCCT directly (measuring, finding faces);
  // a crash in there is reported like any other failure.
  try {
    OCC_CATCH_SIGNALS
    return myEditing ? applyEdit(why) : applyCreate(why);
  } catch (const Standard_Failure& e) {
    why = QString("The modelling kernel could not do that (%1).").arg(e.GetMessageString() ? e.GetMessageString() : "failure");
    return false;
  }
}

bool CommandPanel::applyCreate(QString& why) {
  if (!myDef || !myDef->build) { why = "This command is not available."; return false; }
  std::vector<fc::FeatureId> before;
  for (const auto& f : myDoc.features()) before.push_back(f.id);
  cmd::BuildCtx ctx{myDoc, myArgs, {}};
  if (!myDef->build(ctx)) { why = ctx.why.isEmpty() ? QString("That cannot be built.") : ctx.why; return false; }
  // What was just made remembers the command that made it, and any value that
  // was typed as an expression stays an expression.
  for (const auto& f : myDoc.features()) {
    if (std::find(before.begin(), before.end(), f.id) != before.end()) continue;
    fc::Feature* nf = myDoc.feature(f.id);
    nf->props["cmd"] = myDef->id.toStdString();
    storeArgs(*nf, myDef->inputs, myArgs, [this](const QString& id) { const Row* r = row(id); return r ? r->expr : QString(); });
    bindExpressions(*nf);
  }
  return true;
}

void CommandPanel::bindExpressions(fc::Feature& f) const {
  for (const auto& r : myRows) {
    if (!numeric(r.in.kind)) continue;
    for (auto& q : f.params) {
      if (q.name != r.in.id.toStdString()) continue;
      q.isAngle = r.in.kind == cmd::Kind::Angle;
      // A count or a ratio is a bare number, in any unit.
      q.plain = r.in.kind == cmd::Kind::Count || r.in.kind == cmd::Kind::Ratio;
      // The expression drives this parameter only if the parameter holds what
      // was typed. A command may store something it worked out from it under
      // the same name -- a thickness negated to mean "inside", a height
      // doubled, a position turned into the model's coordinates -- and the
      // expression, evaluated at the next rebuild, would overwrite that with
      // the typed value: a shell made inside came out outside.
      const double typed = myArgs.number(r.in.id);
      const bool same = std::fabs(q.value - typed) <= 1e-9 * std::max(1.0, std::fabs(typed));
      q.expression = same ? r.expr.toStdString() : std::string();
    }
  }
}

bool CommandPanel::applyEdit(QString& why) {
  fc::Feature* f = myDoc.feature(myEditing);
  if (!f) { why = "That feature no longer exists."; return false; }
  // The command builds the feature as it would be made now, and the edited
  // one takes on what it says -- refs, values, options -- keeping its id,
  // name and place in the timeline. Every input, however the command stores
  // it, round-trips this way.
  if (myEditDef && myEditDef->build) {
    std::vector<fc::FeatureId> before;
    for (const auto& g : myDoc.features()) before.push_back(g.id);
    cmd::BuildCtx ctx{myDoc, myArgs, {}, &myBase, myEditing};
    if (!myEditDef->build(ctx)) { why = ctx.why.isEmpty() ? QString("That cannot be built.") : ctx.why; return false; }
    std::vector<fc::FeatureId> made;
    for (const auto& g : myDoc.features())
      if (std::find(before.begin(), before.end(), g.id) == before.end()) made.push_back(g.id);
    f = myDoc.feature(myEditing);
    // One feature -- or a solid and the boolean that consumes it, which is how
    // a Box, a Cylinder and the like are made with Join, Cut or Intersect.
    fc::FeatureId madeOne = made.size() == 1 ? made.front() : 0, madeBool = 0;
    if (f && made.size() == 2 && comesWithBoolean(f->kind)) {
      for (fc::FeatureId id : made)
        if (const fc::Feature* g = myDoc.feature(id)) (isBoolean(g->kind) ? madeBool : madeOne) = id;
      const fc::Feature* b = myDoc.feature(madeBool);
      if (!b || !madeOne || fc::FeatureId(b->p("tool")) != madeOne) madeOne = madeBool = 0;
    }
    const fc::Feature* nf = madeOne ? myDoc.feature(madeOne) : nullptr;
    if (f && nf && nf->kind == f->kind && nf->kind != fc::FeatureKind::Sketch) {
      const std::string cmdId = f->props.count("cmd") ? f->props.at("cmd") : myEditDef->id.toStdString();
      const fc::FeatureId hadBool = booleanOf(myDoc, *f);
      if (hadBool && !madeBool) {
        // Becoming a body of its own takes its boolean out of the timeline:
        // not from under what is built on it.
        const auto on = myDoc.dependents(hadBool);
        if (!on.empty()) {
          const fc::Feature* d = myDoc.feature(on.front());
          const fc::Feature* b = myDoc.feature(hadBool);
          why = QString("%1 is built on %2: this cannot become a body of its own.")
                    .arg(QString::fromStdString(d ? d->name : "A later feature"), QString::fromStdString(b ? b->name : "its operation"));
          for (fc::FeatureId id : made) myDoc.removeFeature(id);
          return false;
        }
      }
      f->params = nf->params;
      f->refs = nf->refs;
      f->props = nf->props;
      f->props["cmd"] = cmdId;
      f->profileOf = nf->profileOf;
      f->profiles = nf->profiles;
      f->axisOrigin = nf->axisOrigin; f->axisDir = nf->axisDir;
      f->planeOrigin = nf->planeOrigin; f->planeNormal = nf->planeNormal; f->planeXDir = nf->planeXDir;
      f->planeFace = nf->planeFace; f->hasPlaneFace = nf->hasPlaneFace;
      const auto exprOf = [this](const QString& id) { const Row* r = row(id); return r ? r->expr : QString(); };
      storeArgs(*f, myEditDef->inputs, myArgs, exprOf);
      bindExpressions(*f);
      if (madeBool && hadBool) {
        // The operation it already has becomes the one chosen now.
        fc::Feature* ob = myDoc.feature(hadBool);
        const fc::Feature* nb = myDoc.feature(madeBool);
        if (ob->kind != nb->kind) {
          // Its name follows, unless the user gave it one.
          const auto word = [](fc::FeatureKind k) {
            return k == fc::FeatureKind::Fuse ? "Fuse" : k == fc::FeatureKind::Cut ? "Cut" : "Intersect";
          };
          const std::string id = std::to_string(ob->id);
          const bool named = ob->name != word(ob->kind) + id;
          ob->kind = nb->kind;
          if (!named) ob->name = word(ob->kind) + id;
        }
        storeArgs(*ob, myEditDef->inputs, myArgs, exprOf);
        myDoc.removeFeature(madeOne);            // and, built on it, the boolean just made
      } else if (madeBool) {
        // It was a body of its own: the boolean just made stays, aimed at the
        // edited solid and placed straight after it.
        fc::Feature* nb = myDoc.feature(madeBool);
        for (auto& q : nb->params) if (q.name == "tool") q.value = double(myEditing);
        nb->props["cmd"] = cmdId;
        storeArgs(*nb, myEditDef->inputs, myArgs, exprOf);
        myDoc.removeFeature(madeOne);
        myDoc.moveFeature(madeBool, myDoc.indexOf(myEditing) + 1);
      } else {
        myDoc.removeFeature(madeOne);
        if (hadBool) myDoc.removeFeature(hadBool, false);
      }
      return true;
    }
    // Not one feature of the same kind: undo what the build added and fall
    // back to editing values in place.
    for (fc::FeatureId id : made) myDoc.removeFeature(id);
    f = myDoc.feature(myEditing);
    if (!f) { why = "That feature no longer exists."; return false; }
    if (comesWithBoolean(f->kind)) {
      // Its rows are not its parameters (a position is given on the plane it
      // sits on, the operation is another feature): copied across by name they
      // would move it.
      why = "This cannot be rebuilt with those values.";
      return false;
    }
  }
  for (const auto& r : myRows) {
    const std::string id = r.in.id.toStdString();
    if (r.in.kind == cmd::Kind::Selection) {
      const auto& picks = myArgs.picks(r.in.id);
      if (cmd::has(r.in.accepts, cmd::Accepts::Profile)) {
        if (const cmd::frames::Regions regions = cmd::frames::regionsOf(picks); regions.any()) {
          f->profileOf = regions.sketch;
          cmd::frames::keepRegions(*f, regions);
        }
      } else {
        f->refs = picks;
      }
      continue;
    }
    for (auto& q : f->params) {
      if (q.name != id) continue;
      if (numeric(r.in.kind)) {
        q.isAngle = r.in.kind == cmd::Kind::Angle;
        q.plain = r.in.kind == cmd::Kind::Count || r.in.kind == cmd::Kind::Ratio;
        q.expression = r.expr.toStdString();
        q.value = myArgs.number(r.in.id);
      } else if (r.in.kind == cmd::Kind::Enum) {
        q.value = myArgs.choice(r.in.id);
      } else if (r.in.kind == cmd::Kind::Bool) {
        q.value = myArgs.flag(r.in.id) ? 1.0 : 0.0;
      }
    }
  }
  // What was entered is what the next edit opens on, not what the command
  // was first run with.
  if (myEditDef)
    storeArgs(*f, myEditDef->inputs, myArgs, [this](const QString& id) { const Row* r = row(id); return r ? r->expr : QString(); });
  return true;
}

bool CommandPanel::rowShown(const QString& id) const {
  for (const auto& r : myRows) {
    if (r.in.id != id || !r.widget) continue;
    int at = -1;
    QFormLayout::ItemRole role;
    myForm->getWidgetPosition(r.widget, &at, &role);
    if (at < 0) return false;
    // A row folded under "More" is there, one press away.
    if (r.extra && !myMoreOpen) return !r.in.when || r.in.when(myArgs);
    return myForm->isRowVisible(at);
  }
  return false;
}

void CommandPanel::applyVisibility() {
  for (auto& r : myRows) {
    if (!r.widget || (!r.in.when && !r.extra)) continue;
    int at = -1;
    QFormLayout::ItemRole role;
    myForm->getWidgetPosition(r.widget, &at, &role);
    if (at >= 0) myForm->setRowVisible(at, (!r.in.when || r.in.when(myArgs)) && (!r.extra || myMoreOpen));
  }
}

bool CommandPanel::hasMore() const {
  return std::any_of(myRows.begin(), myRows.end(), [](const Row& r) { return r.extra; });
}

void CommandPanel::setMoreOpen(bool on) {
  myMoreOpen = on;
  int n = 0;
  for (const Row& r : myRows) if (r.extra) ++n;
  myMore->setVisible(n > 0);
  // "More", and how many as a small dim figure the scene draws; "Less" when open.
  myMore->setText(on ? QString("Less") : QString("More"));
  myMore->setProperty("count", on ? 0 : n);
  applyVisibility();
  emit changed();
}

// What folds: tick boxes, lists and second sizes, while they hold what the
// command opens them with. What is picked, the size the handle drives, the
// first size and the result never do; nor does anything that was changed.
void CommandPanel::sortExtras() {
  bool firstNumber = true, firstPick = true;
  std::vector<Row*> fold;
  for (Row& r : myRows) {
    r.extra = false;
    const cmd::Input& in = r.in;
    bool can = false, same = false;
    // (A row that is not showing as the card opens comes because something
    // was chosen that calls for it: it is never folded away then.)
    const bool showing = !in.when || in.when(myArgs);
    if (in.kind == cmd::Kind::Selection && !in.hidden) {
      // A second or third set of picks nobody has to give (Edges 2, Edges 3)
      // folds while it is empty; what the command is made on never does.
      can = !firstPick && showing && !in.main && in.minCount == 0;
      same = myArgs.picks(in.id).empty();
      firstPick = false;
    } else if (in.hidden || in.main) {
      // Never on the card at all, or always on it.
    } else if (!showing) {
      if (numeric(in.kind)) firstNumber = false;
    } else if (in.kind == cmd::Kind::Bool) {
      can = true;
      same = myArgs.flag(in.id) == in.flag;
    } else if (in.kind == cmd::Kind::Enum) {
      can = in.label != "Operation";
      same = myArgs.choice(in.id) == (in.text.isEmpty() ? 0 : std::max(0, int(in.options.indexOf(in.text))));
    } else if (numeric(in.kind)) {
      bool handled = false;
      if (myHandleDef)
        for (const cmd::Manipulator& m : myHandleDef->manips) if (m.input == in.id) handled = true;
      // (A fitted size that is not the first one is the size of a further
      // set -- Radius 2 -- and folds with it.)
      can = !firstNumber && !handled;
      firstNumber = false;
      const double dflt = in.kind == cmd::Kind::Angle ? in.number * M_PI / 180.0 : in.number;
      same = std::abs(myArgs.number(in.id) - dflt) < 1e-9 && r.expr.isEmpty();
    }
    if (can && same) fold.push_back(&r);
  }
  // One row is not worth a fold.
  if (fold.size() >= 2) for (Row* r : fold) r->extra = true;
  setMoreOpen(false);
}

std::string CommandPanel::pickedNow() const {
  std::string out;
  for (const Row& r : myRows)
    if (r.in.kind == cmd::Kind::Selection) out += r.in.id.toStdString() + "=" + fc::encodeKeys(myArgs.picks(r.in.id)) + ";";
  return out;
}

void CommandPanel::seedRow(Row& r, double value) {
  if (!r.line) return;
  const double shown = r.in.kind == cmd::Kind::Angle ? value * 180.0 / M_PI : isLength(r.in.kind) ? units::show(value) : value;
  r.line->setText(format(shown));
  // The number behind the text, to every digit: the text has fewer.
  r.seeded = true;
  r.seededText = r.line->text();
  r.seededValue = value;
  readRow(r);
  restyle(r);
}

// A new feature's sizes start where they suit what was picked. Only the rows
// nobody has typed in or dragged; a row whose command has nothing to go by
// (nothing picked yet) goes back to the value it is declared with.
void CommandPanel::reseed() {
  if (!myDef || myEditing) return;
  for (Row& r : myRows) {
    if (!r.untouched || !r.in.suggest || !r.line) continue;
    double v = r.in.number;
    bool fitted = false;
    try {
      OCC_CATCH_SIGNALS
      fitted = r.in.suggest(myDoc, myBase, myArgs, v) && std::isfinite(v) && v > 0;
    } catch (const Standard_Failure&) { fitted = false; }
    if (!fitted) {
      r.fit = 0;
      v = r.in.kind == cmd::Kind::Angle ? r.in.number * M_PI / 180.0 : r.in.number;
    } else {
      r.fit = v;
      // What it was last accepted at, where that is still about the size of
      // thing this is: a part rounded at 2 all over goes on being rounded at 2.
      const auto last = myLast.find(myDef->id + "/" + r.in.id);
      if (last != myLast.end() && last->second >= v / 4 && last->second <= v * 4) v = last->second;
    }
    seedRow(r, v);
  }
}

bool CommandPanel::shrinkFitted() {
  bool any = false;
  for (Row& r : myRows) {
    // Only the sizes in play: a row that is not showing (the end radius of a
    // round that has none) is not what the build tripped on.
    if (!r.untouched || !(r.fit > 0) || !r.line || (r.in.when && !r.in.when(myArgs))) continue;
    const double now = myArgs.number(r.in.id);
    // From a remembered value, first to the one worked out for these picks;
    // from that, by halves.
    const double next = std::fabs(now - r.fit) > 1e-12 * std::max(1.0, r.fit) && now > r.fit ? r.fit
                                                                                              : cmd::frames::roundNumber(now / 2);
    if (!(next > 0) || !(next < now)) continue;
    seedRow(r, next);
    any = true;
  }
  return any;
}

bool CommandPanel::preview() {
  myError = validate();
  myPreviewOk = false;
  myBuildFailed = false;
  if (!myError.isEmpty()) {
    if (myDoc.previewing()) myDoc.endPreview();
    return false;
  }
  QString why;
  bool built = true;
  const fc::RecomputeReport rep = myDoc.beginPreview([&] { built = apply(why); });
  if (!built) myError = why;
  else if (!rep.ok) myError = QString::fromStdString(rep.error);
  myPreviewOk = built && rep.ok;
  myBuildFailed = !myPreviewOk;
  // The command would not even begin (something it needs is missing): no
  // size would have helped.
  return built;
}

void CommandPanel::refresh() {
  if (!running() || myBuilding) return;
  // The last preview is still being built in the background (Build.hpp):
  // this one waits its turn, with whatever has been typed by then.
  if (build::busy()) { myTimer->start(); return; }
  myTimer->stop();
  applyVisibility();
  // The picks have changed: the sizes nobody has set start where they suit.
  const std::string picked = pickedNow();
  const bool repicked = picked != myPickedFor;
  if (repicked) { myPickedFor = picked; reseed(); }
  const bool began = preview();
  if (repicked && began && myBuildFailed) {
    // The room at an edge is measured roughly, and what else is nearby can
    // take some of it: a starting value that does not build is tried smaller.
    // (Never a value that was typed -- that one is the user's to change. And
    // each try is the whole model built again, so there are few of them, and
    // none when no fitted size is in play.)
    std::vector<std::pair<QString, double>> first;
    for (const Row& r : myRows)
      if (r.untouched && r.fit > 0 && (!r.in.when || r.in.when(myArgs))) first.emplace_back(r.in.id, myArgs.number(r.in.id));
    int tries = 0;
    while (!first.empty() && myBuildFailed && tries++ < 3 && shrinkFitted()) preview();
    if (myBuildFailed && tries > 0) {
      // Size was not what stood in the way: back to where it started.
      for (const auto& [id, v] : first) if (Row* r = row(id)) seedRow(*r, v);
      preview();
    }
  }
  // The result, ghosted over the model the picks refer to. A datum has no
  // solid to ghost; it is drawn as the datum it will be.
  const bool datum = myDef && myDef->where.panel == "CONSTRUCT";
  // In the colour of what the command will do to the model (previewTint()).
  myVp->setGhostTint(previewTint());
  // A part or a fit changes where parts stand and nothing of the model: its
  // preview is the parts themselves, where they would stand.
  const bool layer = cmd::parts::placesParts(myHandleDef);
  TopoDS_Shape ghost = myPreviewOk && !datum && !layer && !myDoc.body().isNull() ? myDoc.body().shape() : TopoDS_Shape();
  if (myPreviewOk && !datum && !layer) {
    // A step on mesh bodies is previewed by the mesh bodies as they would
    // be, beside the exact ones: the exact shape alone would show nothing
    // changing. (A mesh no step has touched is the very same mesh as before.)
    const fc::MeshParts& now = myDoc.body().meshes();
    const fc::MeshParts& was = myBase.meshes();
    bool differ = now.size() != was.size();
    for (const auto& [id, part] : now) {
      const auto old = was.find(id);
      differ = differ || old == was.end() || old->second.mesh != part.mesh;
    }
    if (differ) {
      BRep_Builder bb;
      TopoDS_Compound all;
      bb.MakeCompound(all);
      if (!ghost.IsNull()) bb.Add(all, ghost);
      for (const auto& [id, part] : now) bb.Add(all, part.shown);
      ghost = all;
    }
  }
  myVp->setGhost(ghost);
  if (layer) myVp->showPlacements();
  myVp->refreshDatums();
  myErrorLabel->setText(myError);
  myErrorLabel->setVisible(!myError.isEmpty());
  myOk->setEnabled(myPreviewOk);
  for (auto& r : myRows) restyle(r);
  myTimer->setInterval(70);
  updateHandles();
  emit changed();
}

void CommandPanel::start(const cmd::Def& def) {
  if (running()) cancel();
  myDef = &def;
  myHandleDef = &def;
  myEditDef = nullptr;
  myEditing = 0;
  // Remember the model as it stands: that is what the picks are made on.
  myBase = myDoc.body();
  const std::vector<fc::ElementKey> preselected = myVp->selectionKeys();
  build(def.name, def.iconName(), def.inputs);
  myTitle->setToolTip(def.summary);
  // Sizes that can be worked out from the picks start there, until one is
  // typed or dragged. What was used last belongs to the design it was used
  // in: an empty design starts afresh.
  for (auto& r : myRows) r.untouched = numeric(r.in.kind) && bool(r.in.suggest);
  myPickedFor = "\x01";
  if (myDoc.features().empty()) myLast.clear();

  // What was already selected flows into the inputs that can take it: select,
  // then invoke, and the command is already satisfied.
  for (const auto& k : preselected)
    for (auto& r : myRows) {
      if (r.in.kind != cmd::Kind::Selection || (r.in.when && !r.in.when(myArgs)) || !accepts(r.in, k)) continue;
      auto picks = myArgs.picks(r.in.id);
      if (r.in.maxCount > 0 && int(picks.size()) >= r.in.maxCount) continue;
      picks.push_back(k);
      myArgs.setPicks(r.in.id, picks);
      break;
    }

  sortExtras();
  cmd::parts::forgetPicks();
  myVp->setBasePlaced(cmd::parts::placesParts(&def));
  myVp->setBase(&myBase);
  myVp->setPickHandler([this](bool hit, const fc::ElementKey& k, Qt::KeyboardModifiers m) {
    onPick(hit, k, m);
  });
  show();
  // Focus the first required selection that still wants something. Failing
  // that, an open-ended selection already in use keeps the clicks (more edges
  // for a fillet), before an optional row after it; then the first optional
  // row still empty; then the first row, so more can be added.
  QString first, required, open, optional;
  for (const auto& r : myRows) {
    if (r.in.kind != cmd::Kind::Selection || (r.in.when && !r.in.when(myArgs)) || (r.extra && !myMoreOpen)) continue;
    const int n = int(myArgs.picks(r.in.id).size());
    if (first.isEmpty()) first = r.in.id;
    if (required.isEmpty() && r.in.minCount >= 1 && n < r.in.minCount) required = r.in.id;
    if (open.isEmpty() && optional.isEmpty() && r.in.maxCount <= 0 && n > 0) open = r.in.id;
    if (optional.isEmpty() && open.isEmpty() && n == 0) optional = r.in.id;
  }
  const QString wanting = !required.isEmpty() ? required : !open.isEmpty() ? open : optional;
  setFocusRow(!wanting.isEmpty() ? wanting : first);
  refresh();
  // The first value is ready to be typed over.
  for (auto& r : myRows)
    if (numeric(r.in.kind) && r.line && wanting.isEmpty()) { r.line->setFocus(); r.line->selectAll(); break; }
}

void CommandPanel::seedFromFeature(const fc::Feature& f) {
  for (auto& r : myRows) {
    const std::string id = r.in.id.toStdString();
    if (r.in.kind == cmd::Kind::Selection) {
      std::vector<fc::ElementKey> picks;
      // The profiles as the feature has them NOW: the kernel follows a picked
      // region when the sketch gains or loses loops and renumbers it, and the
      // copy of the picks kept from when the command ran still says the old
      // place -- which is by now some other region.
      //
      // Letters are regions like any other, and a text picked whole is a pick
      // of its own. A feature from before letters could be picked one by one
      // holds one letter for its whole text: it reopens as the whole text,
      // which is what it builds, and not as that one letter.
      auto liveProfiles = [&] {
        std::vector<fc::ElementKey> live;
        if (!f.profileOf) return live;
        auto put = [&](const fc::ElementKey& k) {
          if (std::find(live.begin(), live.end(), k) == live.end()) live.push_back(k);
        };
        auto tokens = [](const std::string& list) {
          std::vector<std::string> out;
          for (std::size_t at = 0; at <= list.size();) {
            const std::size_t comma = list.find(',', at);
            const std::string tok = list.substr(at, comma == std::string::npos ? std::string::npos : comma - at);
            if (!tok.empty()) out.push_back(tok);
            if (comma == std::string::npos) break;
            at = comma + 1;
          }
          return out;
        };
        // (Only where the command takes whole texts: a revolve of one letter
        // is of that letter.)
        const auto note = f.props.find("letters");
        const bool singly = !cmd::has(r.in.accepts, cmd::Accepts::Text) || (note != f.props.end() && note->second == "1");
        std::vector<fc::Profile> profs;
        if (!singly)
          if (const fc::Feature* sf = myDoc.feature(f.profileOf); sf && sf->sketch) profs = fc::profilesOf(*sf->sketch);
        auto place = [&](int i) {
          if (!singly && i >= 0 && i < int(profs.size()) && profs[std::size_t(i)].textOwner)
            put(refs::text(f.profileOf, profs[std::size_t(i)].textOwner));
          else put(refs::profile(f.profileOf, i));
        };
        const auto it = f.props.find("profiles");
        if (it != f.props.end() && !it->second.empty()) {
          for (const auto& tok : tokens(it->second)) place(std::atoi(tok.c_str()));
        } else if (int(f.p("profile", -1)) >= 0) {
          place(int(f.p("profile", -1)));
        }
        if (const auto whole = f.props.find("texts"); whole != f.props.end() && cmd::has(r.in.accepts, cmd::Accepts::Text))
          for (const auto& tok : tokens(whole->second)) put(refs::text(f.profileOf, std::strtoull(tok.c_str(), nullptr, 10)));
        return live;
      };
      auto isRegion = [&](const fc::ElementKey& k) { return (refs::isProfile(k) || refs::isText(k)) && k.feature == f.profileOf; };
      if (auto it = f.props.find("pick." + id); it != f.props.end()) {
        std::vector<fc::ElementKey> stored = fc::decodeKeys(it->second);
        if (cmd::has(r.in.accepts, cmd::Accepts::Profile) && f.profileOf) {
          const auto live = liveProfiles();
          const bool hadProfiles = std::any_of(stored.begin(), stored.end(), isRegion);
          if (hadProfiles && !live.empty()) {
            stored.erase(std::remove_if(stored.begin(), stored.end(), isRegion), stored.end());
            stored.insert(stored.begin(), live.begin(), live.end());
          }
        }
        myArgs.setPicks(r.in.id, stored);
        continue;
      }
      if (cmd::has(r.in.accepts, cmd::Accepts::Profile)) {
        picks = liveProfiles();
      } else {
        picks = f.refs;
      }
      myArgs.setPicks(r.in.id, picks);
      continue;
    }
    if (auto it = f.props.find("arg." + id); it != f.props.end()) {
      const QString v = QString::fromStdString(it->second);
      if (numeric(r.in.kind) && r.line) {
        const QString num = v.section('|', 0, 0), expr = v.section('|', 1);
        const double value = num.toDouble();
        const double shown = r.in.kind == cmd::Kind::Angle ? value * 180.0 / M_PI
                           : isLength(r.in.kind) ? units::show(value) : value;
        r.line->setText(expr.isEmpty() ? format(shown) : expr);
        r.seeded = expr.isEmpty();
        r.seededText = r.line->text();
        r.seededValue = value;
      } else if (r.combo) {
        r.combo->setCurrentIndex(std::clamp(v.toInt(), 0, std::max(0, r.combo->count() - 1)));
      } else if (r.check) {
        r.check->setChecked(v == "1");
      } else if (r.line) {
        r.line->setText(v);
      }
      continue;
    }
    for (const auto& q : f.params) {
      if (q.name != id) continue;
      if (numeric(r.in.kind) && r.line) {
        const double shown = r.in.kind == cmd::Kind::Angle ? q.value * 180.0 / M_PI
                           : isLength(r.in.kind) ? units::show(q.value) : q.value;
        r.line->setText(q.expression.empty() ? format(shown) : QString::fromStdString(q.expression));
        r.seeded = q.expression.empty();
        r.seededText = r.line->text();
        r.seededValue = q.value;
      } else if (r.combo) {
        r.combo->setCurrentIndex(std::clamp(int(q.value), 0, std::max(0, r.combo->count() - 1)));
      } else if (r.check) {
        r.check->setChecked(q.value != 0.0);
      }
    }
  }
  for (auto& r : myRows) { readRow(r); restyle(r); }
}

bool CommandPanel::edit(fc::FeatureId id) {
  if (running()) cancel();
  const fc::Feature* f = myDoc.feature(id);
  if (!f) return false;
  // The boolean half of a solid made with Join, Cut or Intersect is edited
  // through the solid: one command made both, and its panel is the solid's.
  if (isBoolean(f->kind))
    if (const fc::Feature* solid = myDoc.feature(fc::FeatureId(f->p("tool"))); solid && booleanOf(myDoc, *solid) == id)
      return edit(solid->id);

  // The rows come from the command that made the feature, kept to the ones
  // that correspond to something the feature actually stores.
  std::vector<cmd::Input> inputs;
  QString cmdId;
  if (auto it = f->props.find("cmd"); it != f->props.end()) cmdId = QString::fromStdString(it->second);
  if (cmdId.isEmpty()) cmdId = defaultCommandFor(f->kind);
  const cmd::Def* def = cmd::Registry::instance().find(cmdId);
  std::vector<std::string> covered;
  // A feature that remembers its command's inputs reopens on all of them:
  // the edit rebuilds through the command, which needs every one.
  const bool remembered = def && std::any_of(f->props.begin(), f->props.end(), [](const auto& kv) {
    return kv.first == "cmd" || kv.first.rfind("arg.", 0) == 0 || kv.first.rfind("pick.", 0) == 0;
  });
  if (remembered) inputs = def->inputs;
  else if (def)
    for (const cmd::Input& in : def->inputs) {
      if (in.kind == cmd::Kind::Selection) {
        const bool profile = cmd::has(in.accepts, cmd::Accepts::Profile);
        if (profile ? f->profileOf != 0 : !f->refs.empty()) inputs.push_back(in);
        continue;
      }
      for (const auto& q : f->params)
        if (q.name == in.id.toStdString()) {
          inputs.push_back(in);
          covered.push_back(q.name);
          // Such a step is changed through its own values, the old list
          // among them: that one shows.
          if (in.hidden) { inputs.back().hidden = false; inputs.back().when = nullptr; }
          break;
        }
    }
  // Anything the feature stores that the command did not name still gets a
  // row, so no parameter is out of reach.
  static const char* const kInternal[] = {"tool", "profile", "op", "u", "v"};
  if (!remembered) for (const auto& q : f->params) {
    if (std::find(covered.begin(), covered.end(), q.name) != covered.end()) continue;
    bool internal = false;
    for (const char* k : kInternal) if (q.name == k) internal = true;
    if (internal && def) continue;
    cmd::Input in;
    in.id = QString::fromStdString(q.name);
    in.label = in.id;
    in.kind = q.isAngle ? cmd::Kind::Angle : cmd::Kind::Position;
    in.number = q.value;
    inputs.push_back(in);
  }
  if (inputs.empty()) return false;

  // The model as it was just BEFORE this feature: what its picks were made on.
  const std::size_t at = myDoc.indexOf(id);
  myDoc.beginPreview([&] { myDoc.setMarker(at); });
  myBase = at == 0 ? fc::Body() : myDoc.body();
  myDoc.endPreview();

  myDef = nullptr;
  myHandleDef = def;
  myEditDef = remembered ? def : nullptr;
  myEditing = id;
  // From a copy, and with previews held off: filling a choice or a tick box
  // fires the same signal the user changing it does, the preview that follows
  // rewrites the feature from rows that are not filled yet, and the rest of
  // the filling would then read back the defaults it had just written. (The
  // build can also move the feature in memory, under a reference to it.)
  fc::Feature seed = *f;
  if (remembered && comesWithBoolean(seed.kind) && seed.props.count("arg.op")) {
    // Its operation is the boolean it has NOW (which may have been deleted, or
    // changed, since the command ran), not what was chosen then.
    const fc::Feature* b = myDoc.feature(booleanOf(myDoc, seed));
    seed.props["arg.op"] = !b ? "0" : b->kind == fc::FeatureKind::Fuse ? "1" : b->kind == fc::FeatureKind::Cut ? "2" : "3";
  }
  build("Edit " + QString::fromStdString(seed.name), Timeline::iconFor(seed.kind), inputs);
  myTitle->setToolTip(def ? def->summary : QString());
  myBuilding = true;
  seedFromFeature(seed);
  myBuilding = false;
  syncArgs(QString());
  sortExtras();

  cmd::parts::forgetPicks();
  myVp->setBasePlaced(cmd::parts::placesParts(def));
  myVp->setBase(&myBase);
  myVp->setPickHandler([this](bool hit, const fc::ElementKey& k, Qt::KeyboardModifiers m) {
    onPick(hit, k, m);
  });
  show();
  setFocusRow(QString());
  refresh();
  for (auto& r : myRows)
    if (numeric(r.in.kind) && r.line) { r.line->setFocus(); r.line->selectAll(); break; }
  return true;
}

void CommandPanel::close(bool committed, const QString& what) {
  myTimer->stop();
  if (myDoc.previewing()) myDoc.endPreview();
  myVp->setPickHandler({});
  myVp->setGhostQuick(false);
  myVp->setDraft(TopoDS_Shape());
  myDraftFaces.clear();
  myDraftFor.clear();
  myVp->setGhost(TopoDS_Shape());
  myVp->setAccepts(cmd::Accepts::Any);
  myVp->setHint(QString());
  myVp->showSelection({});
  myDef = nullptr;
  myHandleDef = nullptr;
  myEditDef = nullptr;
  myClosedOn = myEditing;
  myEditing = 0;
  myVp->setHandles({});
  myVp->setBasePlaced(false);
  cmd::parts::forgetPicks();
  myVp->setBase(nullptr);        // back to the document's own body
  myBase = fc::Body();
  hide();
  emit finished(committed, what);
  emit changed();
}

void CommandPanel::accept() {
  if (!running()) return;
  for (auto& r : myRows) readRow(r);
  refresh();
  if (!myPreviewOk) {
    if (myError.isEmpty()) myError = "That does not produce a valid result.";
    myErrorLabel->setText(myError);
    return;
  }
  const QString what = myTitle->text();
  myDoc.endPreview();
  QString why;
  bool built = true;
  const fc::RecomputeReport rep =
      myDoc.transact(what.toStdString(), [&] { built = apply(why); });
  if (!built || !rep.ok) {
    myError = !built ? why : QString::fromStdString(rep.error);
    myErrorLabel->setText(myError + " - the model is unchanged.");
    refresh();
    return;
  }
  // The sizes this was made at are where the next one like it starts: the
  // ones that had a fitted size for what was picked (a pull of a face is not
  // remembered as the radius of a round) and were in play.
  if (myDef)
    for (const Row& r : myRows)
      if (r.in.suggest && r.fit > 0 && numeric(r.in.kind) && (!r.in.when || r.in.when(myArgs)))
        myLast[myDef->id + "/" + r.in.id] = myArgs.number(r.in.id);
  // What it was and what it was given: Enter on another selection does the
  // same again.
  if (myDef) {
    myRepeatDef = myDef->id;
    myRepeat.clear();
    for (const Row& r : myRows) {
      Kept k;
      k.id = r.in.id;
      if (numeric(r.in.kind) && r.line) k.text = r.line->text();
      if (r.combo) k.choice = r.combo->currentIndex();
      if (r.check) k.flag = r.check->isChecked() ? 1 : 0;
      myRepeat.push_back(k);
    }
  }
  close(true, what);
}

bool CommandPanel::canRepeat() const {
  const cmd::Def* d = cmd::Registry::instance().find(myRepeatDef);
  if (!d || !d->build) return false;
  for (const cmd::Input& in : d->inputs)
    if (in.kind == cmd::Kind::Selection && in.minCount >= 1 && !in.optional) return true;
  return false;
}

QString CommandPanel::repeatName() const {
  const cmd::Def* d = cmd::Registry::instance().find(myRepeatDef);
  return d ? d->name : QString();
}

bool CommandPanel::repeat() {
  const cmd::Def* d = cmd::Registry::instance().find(myRepeatDef);
  if (!d || !d->build) return false;
  const std::vector<Kept> kept = myRepeat;
  start(*d);
  myBuilding = true;
  for (const Kept& k : kept) {
    Row* r = row(k.id);
    if (!r) continue;
    if (numeric(r->in.kind) && r->line && !k.text.isEmpty()) { r->line->setText(k.text); r->untouched = false; }
    if (r->combo && k.choice >= 0) r->combo->setCurrentIndex(k.choice);
    if (r->check && k.flag >= 0) r->check->setChecked(k.flag == 1);
  }
  myBuilding = false;
  for (auto& r : myRows) { readRow(r); restyle(r); }
  refresh();
  // Everything it needs was selected: done. Otherwise it stays open, asking.
  if (myPreviewOk) accept();
  return true;
}

void CommandPanel::cancel() {
  if (!running()) return;
  close(false, myTitle->text() + " cancelled");
}

void CommandPanel::keyPressEvent(QKeyEvent* e) {
  if (e->key() == Qt::Key_Escape) { cancel(); return; }
  if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) { accept(); return; }
  QWidget::keyPressEvent(e);
}

// ------------------------------------------------------------- test hooks

// A row folded under "More" that has been given something is on the card:
// what was set is seen. (With a set of picks comes the size that goes with it.)
void CommandPanel::unfold(const QString& id) {
  bool any = false;
  for (std::size_t i = 0; i < myRows.size(); ++i) {
    Row& r = myRows[i];
    if (r.in.id != id || !r.extra) continue;
    r.extra = false;
    any = true;
    if (r.in.kind == cmd::Kind::Selection && i + 1 < myRows.size() && myRows[i + 1].extra &&
        numeric(myRows[i + 1].in.kind) && myRows[i + 1].in.suggest)
      myRows[i + 1].extra = false;
  }
  if (any) setMoreOpen(myMoreOpen);
}

void CommandPanel::setText(const QString& id, const QString& text) {
  Row* r = row(id);
  if (!r || !r->line) return;
  unfold(id);
  r->line->setText(text);
  r->untouched = false;                 // as if typed
  readRow(*r);
  restyle(*r);
  refresh();
}

void CommandPanel::setChoice(const QString& id, int index) {
  if (Row* r = row(id); r && r->combo) {
    if (r->combo->currentIndex() != index) unfold(id);
    r->combo->setCurrentIndex(index);
  }
}

void CommandPanel::setFlag(const QString& id, bool on) {
  if (Row* r = row(id); r && r->check) {
    if (r->check->isChecked() != on) unfold(id);
    r->check->setChecked(on);
  }
}

void CommandPanel::setPicks(const QString& id, std::vector<fc::ElementKey> keys) {
  myArgs.setPicks(id, std::move(keys));
  if (!myArgs.picks(id).empty()) unfold(id);
  if (Row* r = row(id)) restyle(*r);
  if (myFocus == id) myVp->showSelection(myArgs.picks(id));
  refresh();
}

void CommandPanel::focusInput(const QString& id) { setFocusRow(id); }

QString CommandPanel::unitOfRow(const QString& id) const {
  const Row* r = row(id);
  return r && r->unit ? r->unit->text() : QString();
}

// ------------------------------------------------------- drawn with Qt Quick

void CommandPanel::depict(QVariantMap& into) const {
  const auto box = [this](const QWidget* w) {
    const QPoint at = w->mapTo(this, QPoint(0, 0));
    return QVariantMap{{"x", at.x()}, {"y", at.y()}, {"w", w->width()}, {"h", w->height()}};
  };
  const auto shown = [this](const QWidget* w) { return w && w->isVisibleTo(this); };
  const auto words = [&](const QLabel* l) {
    QVariantMap m = box(l);
    m["text"] = shown(l) ? l->text() : QString();
    return m;
  };
  const auto button = [&](const QPushButton* b) {
    QVariantMap m = box(b);
    m["text"] = b->text();
    m["state"] = standing(b);
    return m;
  };
  // A result's picture in an ink, kept once for each.
  const auto resultSource = [this](const QString& name, const QString& ink) {
    static QHash<QString, QString> kept;
    QString& have = kept[name + ink];
    if (have.isEmpty())
      have = qml::keepPixmap(QString("result-%1-%2").arg(name, QString(ink).remove('#')).remove(' '),
                             resultPicture(name, QColor(ink), devicePixelRatioF()));
    return have;
  };

  QVariantMap icon = box(myIcon);
  icon["source"] = myIconSource;
  into["icon"] = icon;
  into["title"] = words(myTitle);
  into["error"] = words(myErrorLabel);
  QVariantMap more = box(myMore);
  more["text"] = shown(myMore) ? myMore->text() : QString();
  more["count"] = myMore->property("count").toInt();
  more["state"] = standing(myMore);
  into["more"] = more;
  into["cancel"] = button(myCancel);
  into["ok"] = button(myOk);

  // The rows are in a scroll area: what shows of them is what is inside it.
  auto* area = qobject_cast<QScrollArea*>(myScroll);
  const QWidget* within = area ? area->viewport() : myHost;
  const QRect port(within->mapTo(this, QPoint(0, 0)), within->size());
  into["port"] = QVariantMap{{"x", port.x()}, {"y", port.y()}, {"w", port.width()}, {"h", port.height()}};

  QVariantList labels, picks, ops, drops, holes;
  // A real widget on show: the scene's sheet is left open over it.
  const auto hole = [&](const QWidget* w, bool clipped) {
    if (!shown(w)) return;
    QRect r(w->mapTo(this, QPoint(0, 0)), w->size());
    if (clipped) r &= port;
    if (!r.isEmpty()) holes << QVariantMap{{"x", r.x()}, {"y", r.y()}, {"w", r.width()}, {"h", r.height()}};
  };
  for (const Row& r : myRows) {
    if (!shown(r.widget)) continue;
    if (shown(r.label) && !r.label->text().isEmpty()) labels << words(r.label);
    if (r.pick) {
      QVariantMap m = box(r.pick);
      m["text"] = r.pick->text();
      m["on"] = myFocus == r.in.id;
      m["has"] = !myArgs.picks(r.in.id).empty();
      m["state"] = standing(r.pick);
      if (r.clear) {
        m["clearX"] = r.clear->x();
        m["clearW"] = r.clear->width();
        m["clearState"] = standing(r.clear);
      }
      picks << m;
    }
    for (std::size_t k = 0; k < r.ops.size(); ++k) {
      const QToolButton* b = r.ops[k];
      const QString name = b->property("result").toString();
      const QString colour = resultColour(name);
      QVariantMap m = box(b);
      m["colour"] = colour;
      m["source"] = resultSource(name, b->isChecked() ? colour : QString(theme::kTextDim));
      m["first"] = k == 0;
      m["last"] = k + 1 == r.ops.size();
      m["state"] = standing(b);
      ops << m;
    }
    if (shown(r.sizes)) {
      QVariantMap m = box(r.sizes);
      m["text"] = r.sizes->text();
      m["state"] = standing(r.sizes);
      drops << m;
    }
    hole(r.line, true);
    hole(r.combo, true);
    hole(r.check, true);
  }
  // Too short a window for every row: the bar they are scrolled with.
  if (area) hole(area->verticalScrollBar(), false);
  into["labels"] = labels;
  into["picks"] = picks;
  into["ops"] = ops;
  into["drops"] = drops;
  into["holes"] = holes;
}

CommandFace::CommandFace(CommandPanel* panel)
    : QmlCard("CommandCard.qml", panel->parentWidget()), myPanel(panel) {
  // Looked at, not touched: every press, hover and wheel turn goes to the
  // widgets underneath.
  setAttribute(Qt::WA_TransparentForMouseEvents, true);
  if (!rootObject()) return;         // the scene did not load: the widgets draw themselves
  myLoaded = true;
  panel->installEventFilter(this);
  // Colours the scenes' common theme does not carry.
  theme::follow(this, [this] {
    set("warn", QString(theme::kWarn));
    set("borderHi", QString(theme::kBorderHi));
    set("accentFill", QString(theme::kAccentDim));
    set("onAccent", QString(theme::kTextOnAcc));
    later();
  });
  // The scene casts the card's shadow: the widget's own would lie under it.
  panel->setGraphicsEffect(nullptr);
  place();
  refresh();
}

bool CommandFace::eventFilter(QObject* o, QEvent* e) {
  switch (e->type()) {
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
      if (o == myPanel) place();
      later();
      break;
    case QEvent::Enter: case QEvent::Leave: case QEvent::LayoutRequest: case QEvent::ChildAdded:
    case QEvent::MouseButtonPress: case QEvent::MouseButtonRelease:
    case QEvent::FocusIn: case QEvent::FocusOut: case QEvent::EnabledChange:
      later();
      break;
    case QEvent::ZOrderChange:
      if (o == myPanel) raise();
      break;
    case QEvent::Paint:
      // A widget of the card is being painted: whatever it would have drawn
      // differently is handed to the scene now, so a picture taken of the
      // window this moment shows the card as it is.
      refresh(false);
      break;
    default: break;
  }
  return QmlCard::eventFilter(o, e);
}

// Looked over once the events already waiting have been dealt with -- as a
// posted call and not a timer, which waits for a quiet moment: a picture of
// the window taken after one busy turn must not show the card a turn behind.
void CommandFace::later() {
  if (!myLoaded || myPending) return;
  myPending = true;
  QMetaObject::invokeMethod(this, [this] { myPending = false; settle(); }, Qt::QueuedConnection);
}

void CommandFace::settle() {
  if (!myPanel) return;
  refresh();
  place();
  // A card that has just opened is shown here and not as it opens: by now it
  // has been placed and laid out and the scene has been told all of it, so
  // the first thing the scene shows is this command and not the last one.
  // (For the moment between, the widgets are seen, drawing themselves.)
  if (!myPanel->isHidden() && isHidden()) { show(); raise(); }
}

// Over the card: the sheet exactly on it, the shadow's margin round it.
void CommandFace::place() {
  if (!rootObject() || !myPanel) return;
  const int pad = get("pad").toInt();
  set("sheetWidth", myPanel->width());
  set("sheetHeight", myPanel->height());
  move(myPanel->x() - pad, myPanel->y() - (pad - 4));
  // The view takes the scene's size by itself, a turn later; taking it now
  // has the scene drawn at that size now.
  resize(myPanel->width() + 2 * pad, myPanel->height() + 2 * pad);
  if (myPanel->isHidden()) hide();
}

void CommandFace::refresh(bool looking) {
  if (!rootObject() || !myPanel) return;
  // Rows come and go with each command: every widget of the card is watched,
  // for the mouse over it, a press, and being painted. (Watching one twice is
  // watching it once.)
  if (looking)
    for (QWidget* w : myPanel->findChildren<QWidget*>()) w->installEventFilter(this);
  QVariantMap now;
  myPanel->depict(now);
  for (auto it = now.constBegin(); it != now.constEnd(); ++it)
    if (!myShown.contains(it.key()) || myShown.value(it.key()) != it.value())
      set(it.key().toLatin1().constData(), it.value());
  myShown = now;
}
