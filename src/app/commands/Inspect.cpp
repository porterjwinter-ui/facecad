// SOLID/INSPECT: the commands that tell you about the model rather than
// changing it.
//
// These are `act` commands, not `build` commands: they open no dialog and take
// no transaction, because wrapping "what does this weigh" in an undo entry
// would be absurd. The registry supports both, which is why they can sit in
// the same table as Extrude.
#include "../CommandRegistry.hpp"
#include "CommandInputs.hpp"
#include "../Icons.hpp"
#include "../IconKit.hpp"

#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include "../MainWindow.hpp"
#include "../Viewport.hpp"
#include "../Measure.hpp"

#include "Document.hpp"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepGProp.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>

#include <QString>

namespace cmd {

void registerInspectCommands() {
  reg({
      "inspect.measure", "Measure", "Measure", "I",
      "Measure whatever is selected: a length, an area, a distance, an angle.",
      {"SOLID", "INSPECT", "", true},
      {},
      {},
      [](MainWindow& w) { w.runMeasure(); },
  });

  reg({
      "inspect.mass", "Center of Mass", "Center of Mass", "",
      "Volume, and where the body balances.",
      {"SOLID", "INSPECT", "", false},
      {},
      {},
      [](MainWindow& w) { w.runMassProperties(); },
  });

  reg({
      "inspect.bounds", "Bounding Box", "Measure", "",
      "The model's overall size.",
      {"SOLID", "INSPECT", "", false},
      {},
      {},
      [](MainWindow& w) { w.runBoundingBox(); },
  });

  reg({
      "inspect.interference", "Interference", "Interference", "",
      "Whether the bodies overlap, and by how much.",
      {"SOLID", "INSPECT", "", false},
      {},
      {},
      [](MainWindow& w) { w.runInterference(); },
  });

  reg({
      "inspect.section", "Section Analysis", "Section Analysis", "",
      "Cut the view with a plane to see inside.",
      {"SOLID", "INSPECT", "", true},
      {},
      {},
      [](MainWindow& w) { w.runSectionAnalysis(); },
  });

  reg({
      "inspect.zebra", "Zebra Analysis", "Zebra Analysis", "",
      "Stripes that show whether surfaces join smoothly.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runAnalysis(1); },
  });
  reg({
      "inspect.curvaturemap", "Curvature Map Analysis", "Curvature Map Analysis", "",
      "Colour by how tightly the surfaces curve.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runAnalysis(2); },
  });
  reg({
      "inspect.draft", "Draft Analysis", "Draft Analysis", "",
      "Colour by whether faces will pull free of a mould (along Z, or the selected face's normal).",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runAnalysis(3); },
  });
  reg({
      "inspect.accessibility", "Accessibility Analysis", "Accessibility Analysis", "",
      "Which faces a tool can reach from a direction (Z, or the selected face's normal).",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runAnalysis(4); },
  });
  reg({
      "inspect.envmap", "Environment Map Analysis", "Environment Map Analysis", "",
      "Reflect a studio around the model: smooth reflections are smooth surfaces.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runAnalysis(5); },
  });
  reg({
      "inspect.comb", "Curvature Comb Analysis", "Curvature Comb Analysis", "",
      "Combs along the selected edges showing their curvature.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runCurvatureComb(); },
  });
  reg({
      "inspect.minradius", "Minimum Radius Analysis", "Minimum Radius Analysis", "",
      "The tightest radius anywhere on the model, and where.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.runMinimumRadius(); },
  });
  reg({
      "inspect.isocurves", "Isocurve Analysis", "Isocurve Analysis", "",
      "Show the surfaces' parameter lines.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.viewport()->setIsocurves(!w.viewport()->isocurves()); },
  });
  reg({
      "inspect.colorcycle", "Body Color Cycling", "Component Color Cycling", "",
      "Give every body its own colour.",
      {"SOLID", "INSPECT", "", false}, {}, {},
      [](MainWindow& w) { w.viewport()->setColorCycling(!w.viewport()->colorCycling()); },
  });

  reg({
      "inspect.count", "Model Statistics", "Parameters", "",
      "Faces, edges, vertices and features.",
      {"SOLID", "INSPECT", "", false},
      {},
      {},
      [](MainWindow& w) { w.runModelStatistics(); },
  });

}

}  // namespace cmd
