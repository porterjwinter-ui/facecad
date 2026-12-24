#include "ConnectionsDialog.hpp"

#include "Theme.hpp"

#include <QComboBox>
#include <QDialog>
#include <QDir>
#include <QFormLayout>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPointer>
#include <QProcess>
#include <QPushButton>
#include <QStackedWidget>
#include <QVBoxLayout>

namespace ai {
namespace {

using Kind = Connection::Kind;

QString stateOf(const Connection& c) {
  if (c.ready()) return c.model.isEmpty() ? QString("Ready") : c.model;
  return c.isApi() ? QString("Add key") : QString("Not installed");
}

class Dialog : public QDialog {
public:
  Dialog(QWidget* parent, Tools& tools, McpServer& mcp, const QString& current)
      : QDialog(parent), use(current), myTools(tools), myMcp(mcp) {
    setWindowTitle("Connections");
    resize(440, 460);
    auto* col = new QVBoxLayout(this);
    col->setContentsMargins(16, 14, 16, 14);
    myPages = new QStackedWidget;
    col->addWidget(myPages);
    theme::sheet(this, [] {
      return QString("QPushButton#row { background:transparent; border:none; border-bottom:1px solid %1; border-radius:0;"
                     " text-align:left; padding:12px 4px; color:%2; font-size:13px; }"
                     "QPushButton#row:hover { background:%3; } QPushButton#row:focus { background:%3; }"
                     "QLabel#state { color:%4; font-size:12px; background:transparent; } QLabel#title { font-size:15px; font-weight:600; }"
                     "QLabel#wrong { color:%5; }").arg(theme::kLine, theme::kText, theme::kHover, theme::kTextDim, theme::kError);
    });
    showList();
  }
  QString use;

private:
  void show(QWidget* page) {
    myPages->addWidget(page);
    myPages->setCurrentWidget(page);
    while (myPages->count() > 1) { QWidget* old = myPages->widget(0); myPages->removeWidget(old); old->deleteLater(); }
  }

  void showList() {
    auto* page = new QWidget;
    auto* col = new QVBoxLayout(page);
    col->setContentsMargins(0, 0, 0, 0);
    col->setSpacing(0);
    for (const Connection& c : connections()) {
      auto* b = new QPushButton(c.name);
      b->setObjectName("row");
      b->setCursor(Qt::PointingHandCursor);
      b->setAutoDefault(false);
      auto* in = new QHBoxLayout(b);
      in->setContentsMargins(0, 0, 6, 0);
      auto* state = new QLabel(stateOf(c));
      state->setObjectName("state");
      state->setAttribute(Qt::WA_TransparentForMouseEvents);
      in->addStretch(1);
      in->addWidget(state);
      b->setAccessibleName(c.name + ", " + state->text());
      connect(b, &QPushButton::clicked, this, [this, c] { showOne(c, false); });
      col->addWidget(b);
    }
    col->addStretch(1);
    auto* foot = new QHBoxLayout;
    auto* add = new QPushButton("Add");
    add->setAutoDefault(false);
    auto* menu = new QMenu(add);
    menu->addAction("Other API", this, [this] { showOne(newConnection(Kind::ChatApi), true); });
    menu->addAction("Other agent", this, [this] { showOne(newConnection(Kind::Acp), true); });
    add->setMenu(menu);
    foot->addWidget(add);
    foot->addStretch(1);
    auto* done = new QPushButton("Done");
    connect(done, &QPushButton::clicked, this, &QDialog::accept);
    foot->addWidget(done);
    col->addLayout(foot);
    show(page);
  }

  void showOne(Connection c, bool fresh) {
    const bool builtIn = c.id.size() != 36;        // one that was added has a made-up id
    auto* page = new QWidget;
    auto* col = new QVBoxLayout(page);
    col->setContentsMargins(0, 0, 0, 0);
    col->setSpacing(12);
    auto* title = new QLabel(fresh ? c.kind == Kind::Acp ? QString("Other agent") : QString("Other API") : c.name);
    title->setObjectName("title");
    col->addWidget(title);
    auto* form = new QFormLayout;
    form->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    form->setVerticalSpacing(10);
    col->addLayout(form);

    QLineEdit *name = nullptr, *program = nullptr, *arguments = nullptr, *address = nullptr, *key = nullptr;
    auto line = [&](const QString& label, const QString& value, const QString& hint = {}) {
      auto* l = new QLineEdit(value);
      l->setPlaceholderText(hint);
      l->setAccessibleName(label);
      form->addRow(label, l);
      return l;
    };
    if (!builtIn) name = line("Name", c.name);
    if (!c.isApi()) {
      auto* row = new QHBoxLayout;
      program = new QLineEdit(c.program);
      program->setAccessibleName("Program");
      auto* find = new QPushButton("Choose");
      find->setAutoDefault(false);
      connect(find, &QPushButton::clicked, program, [this, program] {
        if (const QString p = QFileDialog::getOpenFileName(this, "Program"); !p.isEmpty()) program->setText(p);
      });
      row->addWidget(program, 1);
      row->addWidget(find);
      form->addRow("Program", row);
      if (c.kind == Kind::Acp) arguments = line("Arguments", c.arguments.join(' '), "acp");
    } else {
      if (c.kind == Kind::ChatApi) address = line("Address", c.address, "http://localhost:11434/v1");
      key = line("Key", c.key, c.key.isEmpty() && !c.keyInUse().isEmpty() ? QString("From the environment") : c.kind == Kind::ChatApi ? QString("Optional") : QString());
      key->setEchoMode(QLineEdit::Password);
    }
    // Which model: the ones it says it has, or any name typed.
    QComboBox* model = nullptr;
    if (c.kind != Kind::Acp) {
      model = new QComboBox;
      model->setEditable(true);
      model->setInsertPolicy(QComboBox::NoInsert);
      model->setAccessibleName("Model");
      model->lineEdit()->setPlaceholderText(c.kind == Kind::ChatApi ? QString() : QString("Default"));
      model->setEditText(c.model);
      form->addRow("Model", model);
    }
    if (c.kind != Kind::ChatApi && c.isApi()) address = line("Address", c.address, c.addressInUse());
    // An agent of another kind has its own setting for this.
    QComboBox* commands = nullptr;
    if (c.kind != Kind::Acp) {
      commands = new QComboBox;
      commands->addItems({"Run automatically", "Ask first"});
      commands->setCurrentIndex(c.ask ? 1 : 0);
      commands->setAccessibleName("Commands");
      form->addRow("Commands", commands);
    }

    auto* wrong = new QLabel;
    wrong->setObjectName("wrong");
    wrong->setWordWrap(true);
    wrong->hide();
    col->addWidget(wrong);

    auto read = [=] {
      Connection n = c;
      if (name) n.name = name->text().trimmed();
      if (program) n.program = program->text().trimmed();
      if (arguments) n.arguments = QProcess::splitCommand(arguments->text());
      if (address) n.address = address->text().trimmed();
      if (key) n.key = key->text().trimmed();
      if (model) n.model = model->currentText().trimmed();
      if (commands) n.ask = commands->currentIndex() == 1;
      return n;
    };
    auto say = [wrong](const QString& why) { wrong->setText(why); wrong->setVisible(!why.isEmpty()); };
    if (model) {
      auto ask = [=, this] {
        Connection n = read();
        if (n.isApi() && n.keyInUse().isEmpty() && n.kind != Kind::ChatApi) return;
        if (n.kind == Kind::ChatApi && n.address.isEmpty()) return;
        modelsOf(n, model, [model, say](const QStringList& all, const QString& why) {
          say(why);
          const QString typed = model->currentText();
          model->clear();
          model->addItems(all);
          model->setEditText(typed);
        });
      };
      if (key) connect(key, &QLineEdit::editingFinished, model, ask);
      if (address) connect(address, &QLineEdit::editingFinished, model, ask);
      ask();
    }

    if (c.kind == Kind::ClaudeCode || c.kind == Kind::Codex) {
      auto* in = new QPushButton("Sign in");
      in->setAutoDefault(false);
      connect(in, &QPushButton::clicked, page, [=, this] {
        const Connection n = read();
        if (!n.ready()) { say("Choose the program first"); return; }
        Agent* a = makeAgent(n, myTools, myMcp, QDir::tempPath(), page);
        in->setText("Waiting for the browser");
        connect(a, &Agent::signedIn, in, [in] { in->setText("Signed in"); });
        a->signIn();
      });
      col->addWidget(in, 0, Qt::AlignLeft);
    }
    col->addStretch(1);

    auto* foot = new QHBoxLayout;
    if (!builtIn && !fresh) {
      auto* gone = new QPushButton("Delete");
      gone->setAutoDefault(false);
      connect(gone, &QPushButton::clicked, this, [this, c] { removeConnection(c.id); if (use == c.id) use = chosenConnection(); showList(); });
      foot->addWidget(gone);
    }
    foot->addStretch(1);
    auto* back = new QPushButton("Cancel");
    back->setAutoDefault(false);
    connect(back, &QPushButton::clicked, this, [this] { showList(); });
    foot->addWidget(back);
    auto* save = new QPushButton("Save changes");
    save->setDefault(true);
    connect(save, &QPushButton::clicked, this, [=, this] {
      const Connection n = read();
      if (n.name.isEmpty()) { say("It needs a name"); return; }
      // A key is only ever sent where nobody can read it on the way.
      if (n.address.startsWith("http:") && !n.keyInUse().isEmpty() && !n.address.contains("//localhost") && !n.address.contains("//127.0.0.1")) {
        say("A key needs an address that starts with https");
        return;
      }
      if (n.kind == Kind::ChatApi && !n.ready()) { say("It needs an address and a model"); return; }
      saveConnection(n);
      if (n.ready()) use = n.id;
      showList();
    });
    foot->addWidget(save);
    col->addLayout(foot);
    show(page);
  }

  Tools&          myTools;
  McpServer&      myMcp;
  QStackedWidget* myPages = nullptr;
};

}  // namespace

QString editConnections(QWidget* parent, Tools& tools, McpServer& mcp, const QString& current) {
  Dialog d(parent, tools, mcp, current);
  d.exec();
  return d.use;
}

}  // namespace ai
