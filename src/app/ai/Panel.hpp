// The conversation, down the right of the canvas.
//
// It is a column of the window and not a card over it: a conversation is long
// and stays open while the model changes, so the canvas gives it room and
// nothing on the canvas is ever under it.
//
// It belongs to the design and is kept in its folder (conversation.json): opened
// again, it goes on where it was. A program that keeps its own conversations is
// asked to go on with its own; any other, or one newly turned to, is told what
// has been said since it last knew.
#pragma once

#include "Agent.hpp"
#include "Pieces.hpp"
#include "Voice.hpp"

#include <QFrame>
#include <QJsonArray>
#include <QJsonObject>
#include <QList>
#include <QPointer>

class QHBoxLayout;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QScrollArea;
class QTimer;
class QToolButton;
class QVBoxLayout;

namespace ai {

class Panel : public QFrame {
  Q_OBJECT
public:
  Panel(Tools& tools, McpServer& mcp, std::function<QString(bool make)> folder, QWidget* parent);
  void focusLine();
  // Attach pictures or video from files.
  void attach(const QStringList& paths);
  // As if typed and sent.
  void send(const QString& text);
  void stop();
  bool busy() const { return myBusy; }
  void newConversation();
  // Another design is on screen: its conversation is.
  void opened();
  // The same design, in another folder. `copy`: the one it was is still there
  // with this conversation in it, so whoever was talked to is told it afresh.
  void moved(bool copy = false);
  // Close the program it is talking to; the next message starts it again.
  void letGo();
  // Listen; or, already listening, write down what was said.
  void talk();
  // As if this had been said, with sending asked for or not.
  void heard(const QString& words, bool send);
  // The connection it talks to, by id; empty when there is none.
  QString connection() const { return myConnection.id; }
  void    use(const QString& id);
  // For tests: what the last answer says, and what is attached.
  QString lastSaid() const { return mySaid; }
  int     attached() const { return int(myMedia.size()); }
  QString typed() const;
  void    clearLine();
  Voice*  voice() const { return myVoice; }
  class Asking* asking() const { return myAsking; }
  class Doings* doing() const { return myDoing; }
  // For tests: talk to this one instead of making one.
  void    setAgent(Agent* a);

signals:
  void closed();
  void rested();                       // a turn is over

protected:
  bool eventFilter(QObject* o, QEvent* e) override;
  void dragEnterEvent(QDragEnterEvent* e) override;
  void dropEvent(QDropEvent* e) override;
  void keyPressEvent(QKeyEvent* e) override;
  void mousePressEvent(QMouseEvent* e) override;
  void mouseMoveEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;

private:
  void refresh();                      // the heading, and what to do with no connection
  void showAttached();
  void add(QWidget* w);
  QLabel* passage(const QString& name);
  void did(const QString& what, const QString& detail);
  void showVoice();
  void wire();
  void toEnd();
  void settle();
  void wrong(const QString& why, bool signIn);
  void setBusy(bool on);
  void ask();
  void over(bool heard = true);
  void clear();
  void note(QJsonObject what);
  void keep();
  void showPast();
  QString missed(const QString& text) const;
  void openConnections();

  Tools&     myTools;
  McpServer& myMcp;
  std::function<QString(bool)> myFolder;
  QString     myHome;                  // the folder this conversation is kept in
  QJsonArray  myPast;                  // what was said and done, in order
  QJsonObject mySessions;              // by connection: its own name for this, and how much of it it knows
  bool        mySwitched = false;      // another design came up in the middle of a turn
  Connection myConnection;
  QPointer<Agent> myAgent;
  QList<Media> myMedia;
  QString    myAsked;                  // the last thing sent, to send again after signing in
  QList<Media> myAskedMedia;
  bool       myBusy = false, myAtEnd = true;

  QToolButton*    myName = nullptr;
  QLabel*         myModel = nullptr;
  QScrollArea*    myScroll = nullptr;
  QVBoxLayout*    myTalk = nullptr;
  QPushButton*    myConnect = nullptr;
  QWidget*        myAttachRow = nullptr;
  QHBoxLayout*    myAttachments = nullptr;
  QPlainTextEdit* myLine = nullptr;
  QToolButton*    mySend = nullptr;
  QTimer*         myDraw = nullptr;    // an answer is put up a few times a second, not at every word
  QPointer<Words>  myAnswer;
  QPointer<Doings> myDoing;            // what it did since the last words
  QPointer<Asking> myAsking;           // the question it is waiting on, and any after it
  QList<Question>  myQuestions;
  Voice*          myVoice = nullptr;
  Meter*          myMeter = nullptr;
  QToolButton*    myTalkButton = nullptr;
  bool            mySendHeard = false;
  int             myGrab = -1;         // where on its edge the column is being dragged by
  QString         mySaid;
};

}  // namespace ai
