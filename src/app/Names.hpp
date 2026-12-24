// What a command is CALLED on screen, where that differs from the name it has
// in the code, in saved shortcuts and in the tests.
//
// On screen an operation is ONE word wherever one word says it, and it is the
// word every CAD program uses for it (Fillet, Chamfer, Shell, Pattern): the
// owner asked for the normal names, not ordinary-language ones. A bar of two-
// and three-word labels reads as a jumble. The
// internal name stays, so nothing that looks a command up by name (icons,
// shortcuts, files, tests) changes. Variants that differ only in how they are
// given (3-Point Arc, Center Point Arc) keep their fuller names: they live in
// the More menus, where the difference is the point.
#pragma once

#include <QHash>
#include <QString>

inline QString shownName(const QString& name) {
  static const QHash<QString, QString> k = {
      // solids
      {"Press Pull", "Pull"},
      {"Move/Copy", "Move"},
      {"Offset Face", "Offset"},
      {"Split Body", "Split"},
      {"Rectangular Pattern", "Pattern"},
      {"Circular Pattern", "Circular"},
      {"Pattern on Path", "Path"},
      {"Create Sketch", "Sketch"},
      // meshes: the same words as for solids, in a workspace of their own
      {"Body to Mesh", "Tessellate"},
      {"Mesh Smooth", "Smooth"},
      {"Mesh Shell", "Shell"},
      {"Mesh Combine", "Combine"},
      {"Mesh Reverse", "Reverse"},
      {"Mesh Scale", "Scale"},
      {"Mesh Move", "Move"},
      {"Face Groups", "Group"},
      {"Mesh to Solid", "Convert"},
      // parts and the fits between them
      {"Part Fit", "Fit"},
      {"Insert Part", "Insert"},
      {"Fit Min", "Set min"},
      {"Fit Max", "Set max"},
      {"Fit Free", "Free"},
      // looking and checking
      {"Look At", "Look"},
      {"Home View", "Home"},
      {"Section Analysis", "Section"},
      {"Bounding Box", "Bounds"},
      {"Center of Mass", "Centroid"},
      {"Model Statistics", "Statistics"},
      // sketching
      {"Sketch Dimension", "Dimension"},
      {"2-Point Rectangle", "Rectangle"},
      {"Center Diameter Circle", "Circle"},
      {"3-Point Arc", "Arc"},
      {"Sketch Fillet", "Fillet"},
      {"Sketch Chamfer", "Chamfer"},
      {"Horizontal/Vertical", "Horizontal"},
      {"Fix/UnFix", "Fix"},
      {"Finish Sketch", "Finish"},
      {"Discard Sketch", "Discard"},
      {"Include 3D Geometry", "Include"},
      // the design
      {"Find Command", "Find"},
      {"Copy Step", "Copy"},
      {"Paste Step", "Paste"},
      {"Play Build", "Play"},
      {"Repeat Last", "Repeat"},
      {"Keyboard Shortcuts", "Shortcuts"},
  };
  const auto it = k.find(name);
  return it == k.end() ? name : it.value();
}
