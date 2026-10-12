// The Appearance card: how bodies and faces look.
//
// A card over the canvas, like a command's: say whether it is BODIES or FACES
// being painted, click a look (a plain colour, or the same tint as glass),
// and then click what is to wear it -- as many as you like, one after
// another. What was already selected when a look is clicked wears it at once.
// "None" takes an appearance off again.
//
// It changes how things look and nothing else: no feature is added to the
// history, and each click is one step for Undo.
#pragma once

#include "Appearance.hpp"
#include "Identity.hpp"

#include <QFrame>

#include <functional>
#include <vector>

class QAbstractButton;
class QLabel;
class Viewport;

class AppearancePanel : public QFrame {
  Q_OBJECT
public:
  AppearancePanel(Viewport* vp, QWidget* parent);

  // Puts a look on bodies or on faces (an invalid one takes it off). The
  // window supplies it: it is the window that edits the design.
  using Painter = std::function<void(const Appearance&, const std::vector<fc::ElementKey>& what, bool faces)>;
  void setPainter(Painter p) { myPaint = std::move(p); }

  void open();
  void end();
  bool isOpen() const { return myOpen; }

  // Bodies or faces.
  void setFaces(bool faces);
  bool faces() const { return myFaces; }
  // As a click on a look's swatch: what is selected wears it at once, and it
  // is what the next clicks on the model put on. An invalid one is "None".
  void choose(const Appearance& a);
  bool armed() const { return myArmed; }
  // The design changed some other way (an undo, a delete): what was last
  // painted by way of the selection is not kept to be painted again.
  void forgetLast() { myLast.clear(); myPending.clear(); }
  const Appearance& brush() const { return myBrush; }
  // For tests: the swatch of a look by its name ("Red", "Blue Glass", "None").
  QAbstractButton* swatch(const QString& name) const;

signals:
  void closed();

protected:
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  void place();
  void retarget();
  void restyle();
  void onPick(bool hit, const fc::ElementKey& k);
  std::vector<fc::ElementKey> selectedTargets() const;

  Viewport* myVp = nullptr;
  Painter   myPaint;
  bool      myOpen = false;
  bool      myFaces = false;
  bool      myArmed = false;
  Appearance myBrush;
  // What the last look went on by way of the SELECTION: clicking another
  // look straight after changes those same things, without picking again.
  // (Not what was painted by a click on the model: after a click, the next
  // look chosen is for the next thing clicked.)
  std::vector<fc::ElementKey> myLast;
  bool      myLastFaces = false;
  // Clicks (or the catch of a dragged box) waiting to be painted together.
  std::vector<fc::ElementKey> myPending;
  bool      myFlushQueued = false;

  QAbstractButton* myBodiesBtn = nullptr;
  QAbstractButton* myFacesBtn = nullptr;
  QLabel*   myHint = nullptr;
  std::vector<std::pair<QAbstractButton*, Appearance>> mySwatches;
};
