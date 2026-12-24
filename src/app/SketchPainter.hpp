// Everything 2D that belongs to a sketch, drawn with a real painter.
//
// The sketch used to be handed to the 3D engine as wireframe geometry and
// rebuilt wholesale on every mouse move: no antialiasing, points as a fixed
// marker with no hover or selected state, and a dimension that was a bare
// text label floating near the thing it measured. Here the sketch is DRAWN,
// each frame, straight from the solver's numbers: curves coloured by whether
// they can still move, handles that light up under the cursor, dimensions
// with extension lines, arrows and a box you can grab, constraint badges, the
// tool's preview with a live readout, and the closed profiles shaded so you
// can see when a loop has actually closed.
//
// It also answers "what is under this pixel" for the things it drew, from the
// same geometry it drew them with, so a hit can never disagree with a
// picture.
#pragma once

#include <QPainterPath>
#include <QPointF>
#include <QRectF>
#include <QString>

#include "Document.hpp"
#include "Sketch.hpp"
#include "SketchPlane.hpp"

#include <map>
#include <vector>

class QPainter;
class Viewport;
class SketchSession;

class SketchPainter {
public:
  void setGridVisible(bool on) { myGrid = on; }
  bool gridVisible() const { return myGrid; }
  void setLightBackground(bool on) { myLight = on; }
  // What the sketch shows (the Sketch Palette's checkboxes).
  struct Show { bool constraints = true, dimensions = true, points = true, profiles = true, construction = true; };
  void setShow(const Show& s) { myShow = s; }
  const Show& show() const { return myShow; }
  // A fixed grid step in mm; 0 lets the grid follow the zoom.
  void   setGridStep(double mm) { myGridStep = mm; }
  // The step the grid is drawn at, as of the last frame.
  double gridStep() const { return myDrawnStep; }

  struct Scene {
    const Viewport*      vp = nullptr;
    const fc::Document*  doc = nullptr;
    const SketchSession* session = nullptr;       // may be inactive
    // Finished sketches to draw in the model, by feature id.
    std::vector<fc::FeatureId> visible;
    const std::vector<fc::ElementKey>* selected = nullptr;
    bool hasHover = false;
    fc::ElementKey hover;
    QPointF cursor;
    bool cursorInside = false;
  };
  void paint(QPainter& p, const Scene& scene);

  // --- hit tests against the last frame, in logical pixels ---------------
  bool dimensionAt(const QPointF& pos, fc::sketch::ConstraintId& out) const;
  bool dimensionBox(fc::sketch::ConstraintId id, QRectF& out) const;
  // A closed profile of a finished sketch under the cursor.
  bool profileAt(const QPointF& pos, fc::ElementKey& out) const;
  // Every profile under the cursor, the smallest first; a letter is followed
  // by the whole text it is a letter of (refs::text).
  std::vector<fc::ElementKey> profilesAt(const QPointF& pos) const;
  // The whole text a profile is a letter of. False when it is not a letter.
  bool textOf(const fc::ElementKey& profile, fc::ElementKey& text) const;
  // A finished sketch whose curve passes within a few pixels.
  // Form cages: drawn over form bodies while forms are being worked on.
  void setShowCages(bool on) { myShowCages = on; }
  bool showCages() const { return myShowCages || myCagesForPick; }
  // A command asking for cage parts shows the cages whatever the tab.
  void setCagesForPick(bool on) { myCagesForPick = on; }
  int  cageVertexCount() const { return int(myCageVerts.size()); }
  // A cage vertex (within 7 px) or edge (within 5 px) under the cursor.
  bool formElementAt(const QPointF& pos, bool vertices, bool edges, fc::ElementKey& out) const;
  // One curve of a finished sketch under the cursor.
  bool curveAt(const QPointF& pos, fc::ElementKey& out) const;
  bool sketchAt(const QPointF& pos, fc::FeatureId& out) const;
  // The middle of a profile, for tests that want to click one.
  bool profileCentre(const fc::ElementKey& k, QPointF& out) const;

  // What the last frame drew, so a test can assert the sketch is actually on
  // screen rather than that a function returned.
  struct Stats {
    int curves = 0, points = 0, dimensions = 0, glyphs = 0, profiles = 0;
    int gridLines = 0, finishedSketches = 0, combTeeth = 0;
    bool preview = false;
    bool triad = false;
    bool originLit = false;        // the origin was drawn lit: under the cursor, or picked
    int  blamed = 0;               // constraints drawn as being in the way
    int  hints = 0;                // constraints shown beside the cursor before the click
    int  guidesSettled = 0;        // guide lines drawn in ink, as fully constrained
  };
  const Stats& stats() const { return myStats; }

  // The closed loops of a sketch as polygons in sketch coordinates, outer
  // boundary first then its holes. Cached against the sketch's numbers.
  struct Loop {
    std::vector<QPointF> outer;
    std::vector<std::vector<QPointF>> holes;
    int           index = 0;     // its place among the sketch's profiles
    std::uint64_t text = 0;      // the text entity it is a letter of, or 0
  };
  const std::vector<Loop>& loopsOf(fc::FeatureId id, const fc::sketch::Sketch& s);

private:
  struct Map {
    QPointF o, eu, ev;
    // In perspective the plane does not map affinely; each point is
    // projected through the camera instead.
    const Viewport* vp = nullptr;
    SketchPlane pl;
    QPointF at(double u, double v) const { return vp ? project(u, v) : o + eu * u + ev * v; }
    QPointF project(double u, double v) const;
    QPointF at(const QPointF& uv) const { return at(uv.x(), uv.y()); }
    double  scale() const;      // pixels per model unit
  };
  Map mapFor(const Viewport& vp, const SketchPlane& pl) const;

  void paintGrid(QPainter& p, const Scene& sc, const Map& m, const SketchPlane& pl);
  void paintFinished(QPainter& p, const Scene& sc, const fc::Feature& f);
  void paintActive(QPainter& p, const Scene& sc);
  void paintDimensions(QPainter& p, const Scene& sc, const Map& m);
  void paintGlyphs(QPainter& p, const Scene& sc, const Map& m);
  void paintPreview(QPainter& p, const Scene& sc, const Map& m);

  bool  myGrid = true;
  bool  myLight = false;
  Show  myShow;
  double myGridStep = 0, myDrawnStep = 1;
  Stats myStats;

  struct DimBox { fc::sketch::ConstraintId id; QRectF box; };
  std::vector<DimBox> myDimBoxes;
  struct ProfileHit { fc::ElementKey key; QPainterPath path; fc::ElementKey text; };
  std::vector<ProfileHit> myProfiles;
  struct SketchHit { fc::FeatureId id; QPainterPath path; };
  std::vector<SketchHit> mySketches;
  struct CurveHit { fc::ElementKey key; QPainterPath path; };
  std::vector<CurveHit> myCurves;
  struct CageVertex { fc::ElementKey key; QPointF at; };
  struct CageEdge { fc::ElementKey key; QPointF a, b; };
  std::vector<CageVertex> myCageVerts;
  std::vector<CageEdge> myCageEdges;
  bool myShowCages = false, myCagesForPick = false;
  void paintCages(QPainter& p, const Scene& sc);

  struct LoopCache { std::uint64_t stamp = 0; std::vector<Loop> loops; };
  std::map<fc::FeatureId, LoopCache> myLoops;
};

// A sketch entity as a polyline in sketch coordinates. Shared by the painter
// and by anything else that needs the curve's actual shape.
std::vector<QPointF> sampleEntity(const fc::sketch::Sketch& s, const fc::sketch::Entity& e);
