#include "Pieces.hpp"

#include "Icons.hpp"
#include "Theme.hpp"

#include <QAbstractTextDocumentLayout>
#include <QDesktopServices>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QTextBlock>
#include <QTextTable>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>

namespace ai {

// ----------------------------------------------------------------------- Words

Words::Words(QWidget* parent) : QTextBrowser(parent) {
  setObjectName("aiSaid");
  setFrameShape(QFrame::NoFrame);
  setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);       // a wide table or line of code
  setOpenLinks(false);
  setFocusPolicy(Qt::ClickFocus);
  setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  document()->setDocumentMargin(0);
  document()->setIndentWidth(16);
  connect(this, &QTextBrowser::anchorClicked, this, [](const QUrl& u) {
    if (u.scheme() == "https" || u.scheme() == "http") QDesktopServices::openUrl(u);
  });
  theme::follow(this, [this] { if (!myWords.isEmpty()) setWords(myWords); });
}

void Words::setWords(const QString& markdown) {
  myWords = markdown;
  QTextDocument* d = document();
  d->setMarkdown(markdown, QTextDocument::MarkdownDialectGitHub);
  // Markdown comes with a web page's sizes and none of its space: set as text
  // to be read in a narrow column.
  QTextCursor c(d);
  c.beginEditBlock();
  for (QTextBlock b = d->begin(); b.isValid(); b = b.next()) {
    QTextCursor at(b);
    QTextBlockFormat f = b.blockFormat();
    const bool heading = f.headingLevel() > 0, listed = b.textList() != nullptr, tabled = at.currentTable() != nullptr;
    f.setTopMargin(heading && b != d->begin() ? 8 : 0);
    f.setBottomMargin(tabled ? 0 : listed && b.next().textList() ? 3 : 8);
    f.setLineHeight(tabled ? 100 : 118, QTextBlockFormat::ProportionalHeight);
    at.setBlockFormat(f);
    at.select(QTextCursor::BlockUnderCursor);
    QTextCharFormat t;
    if (heading) { t.setProperty(QTextFormat::FontSizeAdjustment, 0); t.setFontPointSize(font().pointSizeF() > 0 ? font().pointSizeF() + 1 : 11); t.setFontWeight(QFont::DemiBold); at.mergeCharFormat(t); }
    for (auto i = b.begin(); !i.atEnd(); ++i) {
      const QTextFragment part = i.fragment();
      if (!part.charFormat().fontFixedPitch() && !part.charFormat().isAnchor()) continue;
      QTextCursor p(d);
      p.setPosition(part.position());
      p.setPosition(part.position() + part.length(), QTextCursor::KeepAnchor);
      QTextCharFormat g;
      if (part.charFormat().isAnchor()) { g.setForeground(QColor(theme::kAccentHi)); g.setFontUnderline(true); }
      else { g.setFontFamilies({"IBM Plex Mono", "monospace"}); g.setBackground(QColor(theme::kHover)); }
      p.mergeCharFormat(g);
    }
  }
  for (QTextFrame* f : d->rootFrame()->childFrames())
    if (auto* t = qobject_cast<QTextTable*>(f)) {
      QTextTableFormat g = t->format();
      g.setBorderCollapse(true);
      g.setBorder(1);
      g.setBorderStyle(QTextFrameFormat::BorderStyle_Solid);
      g.setBorderBrush(QColor(theme::kLine));
      g.setCellPadding(5);
      g.setCellSpacing(0);
      g.setBottomMargin(8);
      t->setFormat(g);
    }
  c.endEditBlock();
  fit();
}

void Words::fit() {
  document()->setTextWidth(viewport()->width());
  const int wide = document()->idealWidth() > viewport()->width() + 1 ? 14 : 0;     // room for its scroll bar
  setFixedHeight(int(std::ceil(document()->documentLayout()->documentSize().height())) + 2 + wide);
}

void Words::resizeEvent(QResizeEvent* e) { QTextBrowser::resizeEvent(e); if (e->oldSize().width() != e->size().width()) fit(); }
void Words::wheelEvent(QWheelEvent* e) { e->ignore(); }

// ---------------------------------------------------------------------- Doings

Doings::Doings(QWidget* parent) : QFrame(parent) {
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(4);
  myHead = new QToolButton(this);
  myHead->setObjectName("aiDoing");
  myHead->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  myHead->setIconSize(QSize(12, 12));
  myHead->setCheckable(true);
  myHead->setCursor(Qt::PointingHandCursor);
  myHead->setSizePolicy(QSizePolicy::Maximum, QSizePolicy::Fixed);
  col->addWidget(myHead);
  myAll = new QLabel(this);
  myAll->setObjectName("aiDone");
  myAll->setWordWrap(true);
  myAll->setTextFormat(Qt::RichText);
  myAll->setTextInteractionFlags(Qt::TextSelectableByMouse);
  myAll->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Minimum);
  myAll->setContentsMargins(18, 0, 0, 0);
  myAll->hide();
  col->addWidget(myAll);
  connect(myHead, &QToolButton::toggled, this, [this] { show(); });
}

void Doings::add(const QString& what, const QString& detail) {
  if (!myDone.isEmpty() && myDone.last().what == what && (detail.isEmpty() || myDone.last().detail == detail)) return;
  myDone << Done{what, detail.simplified()};
  show();
}

void Doings::settle() { mySettled = true; show(); }

QString Doings::line() const {
  if (myDone.isEmpty()) return {};
  // Now: what it is doing. Afterwards: what it did, each kind of thing once.
  if (!mySettled) return myDone.last().detail.isEmpty() ? myDone.last().what : myDone.last().what + "  " + myDone.last().detail;
  QStringList kinds;
  for (const Done& d : myDone) if (!kinds.contains(d.what)) kinds << d.what;
  return kinds.join(QString::fromUtf8("  \u00B7  "));
}

void Doings::show() {
  const bool open = myHead->isChecked();
  myHead->setIcon(icons::get(open ? "ai-shut" : "ai-open", 24));
  myHead->setText(myHead->fontMetrics().elidedText(line(), Qt::ElideRight, std::max(80, width() - 40)));
  myHead->setAccessibleName(line());
  QStringList rows;
  if (open)
    for (const Done& d : myDone)
      rows << d.what.toHtmlEscaped() + (d.detail.isEmpty() ? QString() : "<br><span style='font-family:\"IBM Plex Mono\",monospace; font-size:11px;'>" +
                                                                              d.detail.left(400).toHtmlEscaped() + "</span>");
  myAll->setText("<div style='line-height:130%'>" + rows.join("<br>") + "</div>");
  myAll->setVisible(open);
}

void Doings::resizeEvent(QResizeEvent* e) { QFrame::resizeEvent(e); if (e->oldSize().width() != e->size().width()) show(); }

// ---------------------------------------------------------------------- Asking

Asking::Asking(const Question& q, QWidget* parent) : QFrame(parent), myQuestion(q) {
  setObjectName("aiAsk");
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(12, 10, 12, 10);
  col->setSpacing(8);
  auto* title = new QLabel(q.title, this);
  title->setObjectName("aiAskTitle");
  col->addWidget(title);
  auto* what = new QLabel(this);
  what->setObjectName("aiAskWhat");
  what->setTextFormat(Qt::PlainText);
  what->setWordWrap(true);
  what->setTextInteractionFlags(Qt::TextSelectableByMouse);
  // All of it: what is allowed is what is read.
  QString shown;
  for (const QChar ch : q.detail) { shown += ch; if (ch == '/' || ch == '=' || ch == '&') shown += QChar(0x200B); }     // where a long one can break
  what->setText(shown);
  what->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Minimum);
  col->addWidget(what);
  auto* row = new QHBoxLayout;
  row->setSpacing(6);
  auto button = [&](const QString& text, Answer a) {
    auto* b = new QPushButton(text, this);
    b->setCursor(Qt::PointingHandCursor);
    connect(b, &QPushButton::clicked, this, [this, a] { answer(a); });
    row->addWidget(b);
    return b;
  };
  button("Allow", Answer::Yes)->setObjectName("aiAllow");
  if (q.always) button("Always allow", Answer::Always);
  button("Don't allow", Answer::No);
  row->addStretch(1);
  col->addLayout(row);
}

void Asking::answer(Answer a) {
  if (!myQuestion.answer) return;
  const auto give = std::exchange(myQuestion.answer, {});
  hide();
  deleteLater();
  emit answered();
  give(a);
}

// ----------------------------------------------------------------------- Meter

Meter::Meter(QWidget* parent) : QWidget(parent) { setFixedHeight(28); }

void Meter::add(double level) {
  myLevels << level;
  while (myLevels.size() > 400) myLevels.removeFirst();
  update();
}

void Meter::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(Qt::NoPen);
  constexpr double kStep = 5, kWide = 3;
  const int n = int(width() / kStep);
  for (int i = 0; i < n; ++i) {
    const qsizetype at = myLevels.size() - 1 - i;
    const double v = at >= 0 ? myLevels[at] : 0, h = std::max(kWide, v * height());
    p.setBrush(QColor(at >= 0 ? theme::kAccent : theme::kLine));
    p.drawRoundedRect(QRectF(width() - (i + 1) * kStep, (height() - h) / 2, kWide, h), kWide / 2, kWide / 2);
  }
}

}  // namespace ai
