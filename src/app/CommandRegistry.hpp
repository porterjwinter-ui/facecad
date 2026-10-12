// The command registry: every command in the app as DATA, not as code.
//
// Adding a command used to mean four edits in four files -- a ribbon line, a
// bespoke task dialog, a handler on MainWindow, and a kernel case -- and no two
// commands ended up behaving quite alike. With several hundred Fusion commands
// to cover, that is not a scaling problem, it is a wall.
//
// A command is now a DECLARATION: what it is called, where it lives, what it
// needs selected, what values it collects, and what it does with them. From
// that one declaration the app derives
//
//   * the ribbon button and its dropdown entry,
//   * the dialog, generated from the inputs,
//   * the selection filter and the "pick 2 faces" prompt,
//   * live preview, commit-as-one-transaction, and undo,
//   * the keyboard shortcut and the marking-menu entry,
//   * and the self-test's coverage report.
//
// So a command that Fusion has and this app does not is one CommandDef away,
// and every command gets the same behaviour for free rather than by care.
#pragma once

#include <QString>
#include <QStringList>
#include <functional>
#include <vector>

#include "Document.hpp"

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

class QWidget;
class MainWindow;

namespace cmd {

class Args;

// What an input collects. The kind decides the widget, the validation and the
// units, so a command never builds a widget itself.
enum class Kind {
  // A COORDINATE. Zero is a perfectly good X, so it is never rejected --
  // unlike a displacement, where zero means the command would do nothing.
  // Conflating the two made every primitive fail validation on its own
  // defaults, because its origin sits at 0,0,0.
  Position,
  Distance,     // a displacement in mm, may be negative, zero is a no-op
  Length,       // mm, must be positive
  Angle,        // degrees in the UI, radians in the kernel
  Count,        // integer >= 1
  Ratio,        // a plain number: a scale factor, never converted
  Bool,
  Enum,         // one of `options`
  Text,
  Selection,    // geometry picked in the canvas
};

// What a Selection input accepts. A command declares this and the viewport's
// filter follows, so hover pre-highlight and picking always agree with what the
// command can actually use.
enum class Accepts : std::uint32_t {
  None     = 0,
  Face     = 1u << 0,
  PlanarFace = 1u << 1,
  Edge     = 1u << 2,
  Vertex   = 1u << 3,
  Body     = 1u << 4,
  Sketch   = 1u << 5,
  Profile  = 1u << 6,
  Plane    = 1u << 7,   // origin or construction plane
  Axis     = 1u << 8,
  Point    = 1u << 9,
  SketchCurve = 1u << 10,  // one curve of a finished sketch
  FormVertex  = 1u << 11,  // the cage of a form body
  FormEdge    = 1u << 12,
  FormFace    = 1u << 13,
  // A whole text of a sketch -- all its letters, however many it comes to
  // have -- beside its letters one by one, which are Profiles.
  Text        = 1u << 14,
  // One face group of a mesh body. (A mesh whole is a Body.)
  MeshGroup   = 1u << 15,
  Any      = 0xffffffffu,
};
inline Accepts operator|(Accepts a, Accepts b) {
  return Accepts(std::uint32_t(a) | std::uint32_t(b));
}
inline bool has(Accepts set, Accepts bit) {
  return (std::uint32_t(set) & std::uint32_t(bit)) != 0;
}

class Args;

struct Input {
  QString  id;            // stable key, used to read the value back
  QString  label;         // what the dialog shows
  Kind     kind = Kind::Distance;
  double   number = 0;    // default for numeric kinds
  bool     flag = false;  // default for Bool
  QString  text;          // default for Text / Enum
  QStringList options;    // for Enum
  Accepts  accepts = Accepts::None;
  int      minCount = 1;  // for Selection
  int      maxCount = 1;  // -1 == unlimited
  bool     optional = false;
  QString  hint;          // shown under the field when it needs saying
  // Shown only when this says so (the extrude's second distance only for
  // Two Sides); empty: always.
  std::function<bool(const Args&)> when;
  // Never shown: an input from before the command was laid out as it is now,
  // kept so designs made then reopen and whatever sets it by id still works
  // (Def::sync says what it means in the inputs that replaced it).
  bool     hidden = false;
  // Always on the card, never folded under "More".
  bool     main = false;
  // Other words for its options on the command line, "word=Option" each
  // ("sym=Same as End 1").
  QStringList also;
  // A starting value worked out from what has been picked: a radius that
  // suits the edge, a wall that suits the body. `number` is in millimetres
  // whatever the part is -- 3 is half of a 6 mm bracket and nothing at all on
  // a 600 mm one. Asked each time the picks change, and used only while the
  // field still holds what it opened with: never over a value that was typed
  // or dragged, and never when a feature is being edited. False: nothing to
  // go by yet, `number` stands.
  std::function<bool(const fc::Document& doc, const fc::Body& base, const Args&, double& out)> suggest;
};

// The values a command was given, addressed by input id. Passed to the build
// function, which is the only thing a command author writes.
class Args {
public:
  double number(const QString& id, double dflt = 0) const;
  int    count(const QString& id, int dflt = 1) const;
  bool   flag(const QString& id, bool dflt = false) const;
  QString text(const QString& id) const;
  int    choice(const QString& id) const;          // index into options
  const std::vector<fc::ElementKey>& picks(const QString& id) const;
  fc::ElementKey pick(const QString& id) const;    // first, or a null key
  bool   hasPick(const QString& id) const;

  void setNumber(const QString& id, double v);
  void setFlag(const QString& id, bool v);
  void setText(const QString& id, const QString& v);
  void setChoice(const QString& id, int v);
  void setPicks(const QString& id, std::vector<fc::ElementKey> v);

private:
  struct Slot {
    double number = 0;
    bool flag = false;
    QString text;
    int choice = 0;
    std::vector<fc::ElementKey> picks;
  };
  std::vector<std::pair<QString, Slot>> mySlots;
  Slot&       slot(const QString& id);
  const Slot* find(const QString& id) const;
};

// Where a command sits, so the ribbon is generated rather than hand-written.
struct Where {
  QString tab;       // "SOLID", "SKETCH", ...
  QString panel;     // "CREATE", "MODIFY", ...
  QString submenu;   // "" == top level of the dropdown
  bool    pinned = false;
};

// What running the command does. Return false to report failure without
// committing; the reason goes in `why`.
struct BuildCtx {
  fc::Document& doc;
  const Args&   args;
  QString       why;          // set this on failure
  // The model the picks were made on. For a new feature that is the model
  // as it stands; for an edit it is the model just BEFORE the feature being
  // edited -- the finished model already has that feature's effect in it,
  // and a build that measures from it (where a face is, which edges ring it)
  // measures the result of what it is about to redo.
  const fc::Body* base = nullptr;
  // The step being changed, 0 while a new one is made: for a build that has
  // to tell what that step already holds (the mesh an inserted file gave it)
  // from what it would read afresh.
  fc::FeatureId editing = 0;
  const fc::Body& body() const { return base ? *base : doc.body(); }
  // The bodies of that model.
  std::vector<std::pair<fc::FeatureId, TopoDS_Shape>> bodies() const { return doc.bodyParts(body()); }
};

// Where an on-canvas handle sits. Computed by the command from its current
// picks and values, every time they change.
struct Frame {
  gp_Pnt origin;            // where the value is zero
  gp_Dir dir;               // Linear: the way the value grows. Angular: the axis.
  gp_Dir ref {1, 0, 0};     // Angular only: where zero sits, perpendicular to dir
  double radius = 0;        // Angular only: how far out the arc is drawn
  double scale = 1;         // Linear only: model distance per unit of value
};

// A handle on the canvas that drives one numeric input: the arrow you drag on
// an Extrude or a Press Pull, the arc you swing on a Revolve. Dragging it
// writes the input as if it had been typed, so the panel, the preview and the
// handle can never disagree.
struct Manipulator {
  enum class Type { Linear, Angular };
  Type    type = Type::Linear;
  QString input;            // the numeric input it drives
  // False when there is nothing to put a handle on yet -- nothing picked.
  std::function<bool(const fc::Document& doc, const fc::Body& base,
                     const class Args& args, Frame& out)> frame;
};

struct Def {
  QString id;                 // stable, unique: "solid.extrude"
  QString name;               // "Extrude", as shown
  QString icon;               // an Icons name; defaults to `name`
  QString shortcut;
  QString summary;            // one line, for the tooltip and the docs
  Where   where;
  std::vector<Input> inputs;
  // The work. Called inside a transaction for commit, and speculatively for
  // preview -- so it must be a pure function of (doc, args) with no UI.
  std::function<bool(BuildCtx&)> build;
  // Commands that are not feature-producing (view changes, mode switches) set
  // this instead; they get no dialog and no transaction.
  std::function<void(MainWindow&)> act;
  // The handles this command puts on the canvas.
  std::vector<Manipulator> manips;
  // Inputs that say the same thing two ways (an old list and the lists that
  // replaced it) are kept in step here: called when the choice `changed` was
  // made, and with an empty id when the values were filled in from a step
  // that is there already.
  std::function<void(Args&, const QString& changed)> sync;
  bool implemented() const { return bool(build) || bool(act); }
  QString iconName() const { return icon.isEmpty() ? name : icon; }
};

// The registry. Definitions are added once at startup and never removed, so
// pointers into it stay valid for the life of the app.
class Registry {
public:
  static Registry& instance();

  void add(Def d);
  const Def* find(const QString& id) const;
  const Def* findByName(const QString& tab, const QString& name) const;
  const std::vector<Def>& all() const { return myDefs; }

  QStringList tabs() const;
  QStringList panels(const QString& tab) const;
  std::vector<const Def*> in(const QString& tab, const QString& panel) const;

  // Coverage, for the self-test and for the progress report: how much of the
  // declared command surface is actually built.
  int declared() const { return int(myDefs.size()); }
  int implemented() const;
  QStringList unimplemented() const;

private:
  std::vector<Def> myDefs;
};

// Register everything. One translation unit per area of the toolbar.
void registerSolidCommands();      // commands/Primitives.cpp: primitives, Extrude, Revolve, Sweep, Pipe, Coil
void registerModifyCommands();     // commands/Modify.cpp:     Press Pull, Fillet, Chamfer, Shell, Hole, patterns ...
void registerConstructCommands();  // commands/Construct.cpp:  planes, axes, points
void registerInspectCommands();
void registerSurfaceCommands();
void registerFormCommands();       // commands/Form.cpp:       subdivision cages    // commands/Surface.cpp:    surface bodies    // commands/Inspect.cpp:    Measure, Section Analysis ...
void registerMeshCommands();       // commands/Mesh.cpp:       mesh bodies
void registerPartsCommands();      // commands/Parts.cpp:      parts, and the fits between them
void registerAll();

}  // namespace cmd
