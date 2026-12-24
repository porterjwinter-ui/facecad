// The panel a command runs in: docked at the side of the canvas, never over it.
//
// Every modelling command has the same shape -- pick some geometry, give some
// values, see the result, accept or cancel -- and the first version of this
// app gave each one a floating dialog of spin boxes. Three things were wrong
// with that, and they are what this fixes:
//
//  * Picks reached a command once, when its dialog opened, and only its first
//    input. Here the focused selection row takes every click on the canvas
//    while the command runs, rows can be refocused, and a pick can be undone.
//  * Values were numbers. Here every value is an EXPRESSION: type 12, or
//    thickness * 2, and the feature stays bound to it.
//  * A feature could not be reopened with what it was made from. Here editing
//    a feature is the same panel, filled in from the feature.
//
// While a command runs the canvas shows the model as it was BEFORE the
// command, which is what the picks refer to, with the result as a translucent
// ghost over it.
//
// The card is DRAWN with Qt Quick (CommandFace, qml/CommandCard.qml): its
// sheet and shadow, its heading, hint and labels, the pick rows, the Result
// buttons, the fold line, the message and Cancel / OK. Those stay the widgets
// they were -- laid out, hovered, clicked and asked for their tool tips exactly
// as before -- under the scene, which lets every mouse event through. What is
// TYPED INTO or opens a list stays a real widget on show: the scene leaves a
// hole in its sheet over each field, list and tick box.
#pragma once

#include "CommandRegistry.hpp"
#include "Document.hpp"
#include "Qml.hpp"

#include <QColor>
#include <QPointer>
#include <TopoDS_Face.hxx>
#include <QString>
#include <QVariant>
#include <QWidget>

#include <functional>
#include <map>
#include <vector>

class QCheckBox;
class QComboBox;
class QFormLayout;
class QLabel;
class QLineEdit;
class QPushButton;
class QTimer;
class QToolButton;
class QVBoxLayout;
class Viewport;

class CommandPanel : public QWidget {
  Q_OBJECT
public:
  // For tests: the unit shown beside a numeric row.
  QString unitOfRow(const QString& id) const;
  CommandPanel(fc::Document& doc, Viewport* vp, QWidget* parent = nullptr);
  ~CommandPanel() override;

  // Start a command. Whatever is already selected flows into its inputs.
  void start(const cmd::Def& def);
  // Reopen an existing feature with what it was made from.
  bool edit(fc::FeatureId id);
  bool running() const { return myDef != nullptr || myEditing != 0; }
  // The step being changed; 0 while a new one is being made.
  fc::FeatureId editing() const { return myEditing; }
  // The step the command that last closed was changing; 0 when it made one.
  fc::FeatureId closedOn() const { return myClosedOn; }
  int  wantedHeight() const;
  QString title() const;

  void accept();     // OK
  void cancel();

  // --- driving it without a mouse, for tests ------------------------------
  QStringList inputIds() const;
  void setText(const QString& id, const QString& text);     // a value or expression
  void setChoice(const QString& id, int index);
  void setFlag(const QString& id, bool on);
  void setPicks(const QString& id, std::vector<fc::ElementKey> keys);
  // Whether an input's row is showing (its condition, if any, holds).
  bool rowShown(const QString& id) const;
  // Whether an input of a command can take this pick.
  bool takes(const cmd::Input& in, const fc::ElementKey& k) const { return accepts(in, k); }
  void focusInput(const QString& id);
  QString focusedInput() const { return myFocus; }
  const cmd::Args& args() const { return myArgs; }
  QString error() const { return myError; }
  bool    valid() const { return myError.isEmpty(); }
  bool    previewOk() const { return myPreviewOk; }
  // Run the pending preview now rather than on the next timer tick.
  void flush();
  // The preview as it stands with `more` done to the design on top of it,
  // and the parts shown where that puts them: for a fit's motion played
  // while its card is open (nothing of the card changes). With nothing more,
  // the preview as it was. False when there is no good preview to add to.
  bool previewWith(const std::function<void()>& more);
  // The sizes remembered from one command to the next belong to the design
  // they were used in: another design starts afresh.
  void forgetSizes() { myLast.clear(); }
  // The rows a command seldom needs are folded under "More": whether there
  // are any, and whether they show.
  // The last command that was accepted, run again on what is selected now,
  // with the values it had. True when it ran (or is open, wanting more).
  // Only a command that is made ON something: one that needs nothing picked
  // (a box) run again would be a second copy in the same place.
  bool canRepeat() const;
  QString repeatName() const;
  bool repeat();
  // The step `id`, made again on what is selected now with the values it has.
  bool startLike(fc::FeatureId id);
  // What a click on an edge puts in the number being typed (a dimension's
  // name, or a length): asked of the window, which knows the design.
  void setLinkSource(std::function<QString(const fc::ElementKey&)> fn) { myLinkFor = std::move(fn); }
  bool hasMore() const;
  bool moreOpen() const { return myMoreOpen; }
  void setMoreOpen(bool on);

  // For the scene that draws the card: everything on show that is not typed
  // into, where it is and in the state it is in, by the scene's names; and
  // the places of the fields, which the scene leaves clear.
  void depict(QVariantMap& into) const;

signals:
  // The panel closed. `committed` says whether the model changed.
  void finished(bool committed, QString what);
  // The preview changed, or the panel opened or closed: redraw what shows it.
  void changed();

protected:
  void keyPressEvent(QKeyEvent*) override;
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  struct Row {
    cmd::Input in;
    QWidget*   widget = nullptr;     // the editor
    QLineEdit* line = nullptr;       // numeric kinds
    QComboBox* combo = nullptr;
    QCheckBox* check = nullptr;
    QPushButton* pick = nullptr;     // selection kinds
    QToolButton* clear = nullptr;    // the x inside a selection row
    QToolButton* sizes = nullptr;    // the standard sizes beside a length
    std::vector<QToolButton*> ops;   // the Result row's buttons
    QLabel*    label = nullptr;
    QLabel*    unit = nullptr;       // the unit beside a numeric row
    QString    expr;                 // the text of a numeric row, when not a plain number
    bool       bad = false;
    // A numeric row filled from a stored value: the text shown and the exact
    // number behind it. Until the user changes the text, the number is the
    // value -- not the text read back, which has fewer digits.
    bool       seeded = false;
    QString    seededText;
    double     seededValue = 0;
    // A numeric row of a NEW feature that still holds the value it opened
    // with: free to be given a starting value that suits what is picked
    // (cmd::Input::suggest). Typing in it or dragging its handle ends that.
    bool       untouched = false;
    // The value worked out for it from the picks, 0 when there was none.
    double     fit = 0;
    // Folded under "More" until asked for.
    bool       extra = false;
  };
  // Decide which rows fold, for the values as they stand.
  void sortExtras();
  struct Kept { QString id, text; int choice = -1, flag = -1; };
  QString           myRepeatDef;
  std::vector<Kept> myRepeat;
  std::function<QString(const fc::ElementKey&)> myLinkFor;
  QString      myLinkRow;                // the number row last typed in
  bool         linkable(const cmd::Input& in) const;
  QPushButton* myMore = nullptr;
  bool         myMoreOpen = false;

  void build(const QString& title, const QString& icon, std::vector<cmd::Input> inputs);
  void close(bool committed, const QString& what);
  void clearRows();
  Row* row(const QString& id);
  // Show only the rows whose condition holds for the values as they are.
  void applyVisibility();
  const Row* row(const QString& id) const;
  void readRow(Row& r);
  void syncArgs(const QString& changed);
  void unfold(const QString& id);
  // Tie each typed expression to the feature parameter that holds the typed
  // value, and say which parameters are bare numbers.
  void bindExpressions(fc::Feature& f) const;
  void restyle(Row& r);
  void setFocusRow(const QString& id);
  void advanceFocus();
  void onPick(bool hit, const fc::ElementKey& k, Qt::KeyboardModifiers mods);
  bool accepts(const cmd::Input& in, const fc::ElementKey& k) const;
  QString validate();
  void schedule();
  void refresh();
  // The edit itself, shared by preview and commit so they cannot differ.
  bool apply(QString& why);
  bool applyCreate(QString& why);
  bool applyEdit(QString& why);
  void seedFromFeature(const fc::Feature& f);
  // While an arrow is dragged: the piece it is pulling out, drawn straight
  // from what was picked -- nothing rebuilt. False when this command has no
  // such piece (a round, a pattern): its preview is then the quick result.
  bool showDraft(int manip);
  std::vector<TopoDS_Face> myDraftFaces;
  std::string    myDraftFor;
  // Put the command's handles on the canvas for the current picks and values.
  void updateHandles();
  void onHandle(int index, double value, bool finished);
  // Starting values that suit what is picked, for the rows still untouched.
  void reseed();
  void seedRow(Row& r, double value);
  // Make the fitted values smaller (or, from a remembered value, go back to
  // the fitted one). False when there is nothing left to try.
  bool shrinkFitted();
  // Work out the preview for the values as they stand. False when the values
  // themselves were refused and nothing was built.
  bool preview();
  std::string pickedNow() const;
  // The colour the preview wears on the canvas: what the command will do to
  // the model, in the mode of the moment.
  QColor previewTint() const;

  fc::Document&  myDoc;
  Viewport*      myVp = nullptr;
  const cmd::Def* myDef = nullptr;
  const cmd::Def* myHandleDef = nullptr;   // whose handles are shown (create or edit)
  const cmd::Def* myEditDef = nullptr;   // an edit that rebuilds through its command
  fc::FeatureId  myEditing = 0;
  fc::FeatureId  myClosedOn = 0;
  cmd::Args      myArgs;
  std::vector<Row> myRows;
  QString        myFocus;
  QString        myError;
  bool           myPreviewOk = false;
  bool           myBuilding = false;
  bool           myBuildFailed = false;    // the values were fine and the model could not be built from them
  fc::Body       myBase;
  std::vector<int> myHandleOf;             // which manipulator each handle on the canvas is
  std::string    myPickedFor;              // the picks the starting values were last worked out for
  // What a fitted value was last accepted at, by command and input: the next
  // run starts there where that still suits what is picked.
  std::map<QString, double> myLast;

  QLabel*       myTitle = nullptr;
  QLabel*       myIcon = nullptr;
  QString       myIconName;              // whose picture myIcon shows
  QString       myIconSource;            // the same picture, for the scene
  QLabel*       myErrorLabel = nullptr;
  QFormLayout*  myForm = nullptr;
  QWidget*      myScroll = nullptr;
  QWidget*      myHost = nullptr;
  QPushButton*  myOk = nullptr;
  QPushButton*  myCancel = nullptr;
  QTimer*       myTimer = nullptr;
};

// The card, drawn with Qt Quick over the widget card `panel`. It follows the
// card wherever that is put, is bigger than it by the room its shadow needs,
// and takes no mouse events: those go to the widgets under it.
class CommandFace : public QmlCard {
  Q_OBJECT
public:
  explicit CommandFace(CommandPanel* panel);

protected:
  bool eventFilter(QObject*, QEvent*) override;

private:
  void place();
  void later();
  void settle();
  void refresh(bool looking = true);
  QPointer<CommandPanel> myPanel;
  bool myLoaded = false;       // the scene is there to be drawn
  bool myPending = false;      // settle() is on its way
  QVariantMap myShown;
};
