#include "Project.hpp"

#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QFileInfo>

#include <algorithm>
#include <functional>

namespace project {
namespace {

const char* kNotes =
    "# About this design\n"
    "\n"
    "Read by any AI that works on this design, and kept up to date by it.\n"
    "\n"
    "## What it is\n"
    "\n"
    "## Decisions and sizes\n"
    "\n"
    "## Sources\n"
    "\n"
    "## Still to do\n";

}  // namespace

bool isOne(const QString& folder) { return QDir::cleanPath(folder).endsWith(".facecad", Qt::CaseInsensitive); }

QString designIn(const QString& folder) {
  const QDir d(folder);
  const QString named = d.filePath(QFileInfo(QDir::cleanPath(folder)).completeBaseName() + ".fcad");
  if (QFileInfo(named).isFile()) return named;
  // The folder was renamed by hand: the newest there is.
  const QFileInfoList all = d.entryInfoList({"*.fcad"}, QDir::Files, QDir::Time);
  return all.isEmpty() ? QString() : all.first().filePath();
}

QString folderFor(const QString& design) {
  const QFileInfo f(design);
  if (isOne(f.absolutePath())) return f.absolutePath();
  // Beside it, and not one that holds some other design.
  const QString base = f.absolutePath() + "/" + f.completeBaseName();
  QString to = base + ".facecad";
  for (int n = 2; !designIn(to).isEmpty(); ++n) to = QString("%1 %2.facecad").arg(base).arg(n);
  return to;
}

QString pathFor(const QString& chosen) {
  const QFileInfo f(QDir::cleanPath(chosen));
  QString name = f.fileName();
  for (const char* end : {".fcad", ".facecad"})
    if (name.endsWith(QLatin1String(end), Qt::CaseInsensitive)) name.chop(int(qstrlen(end)));
  // Saved while looking inside a design's folder: beside that one, not in it.
  QString in = f.absolutePath();
  while (isOne(in)) in = QFileInfo(in).absolutePath();
  return QString("%1/%2.facecad/%2.fcad").arg(in, name);
}

bool prepare(const QString& folder) {
  if (!QDir().mkpath(folder)) return false;
  QFile f(folder + "/AGENTS.md");
  if (!f.exists() && f.open(QIODevice::WriteOnly)) f.write(kNotes);
  return true;
}

QString notes(const QString& folder) {
  QFile f(folder + "/AGENTS.md");
  return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.read(20000)) : QString();
}

bool bring(const QString& from, const QString& to, bool copy) {
  const QDir a(from), b(to);
  bool all = true;
  QDirIterator it(from, QDir::Files | QDir::Hidden | QDir::NoSymLinks, QDirIterator::Subdirectories);
  QStringList files;
  while (it.hasNext()) files << a.relativeFilePath(it.next());
  for (const QString& f : files) {
    if (!f.contains('/') && f.endsWith(".fcad", Qt::CaseInsensitive)) continue;
    const QString target = b.filePath(f), next = target + ".part";
    QDir().mkpath(QFileInfo(target).absolutePath());
    // The copy is whole before it takes the place of anything.
    QFile::remove(next);
    if (!QFile::copy(a.filePath(f), next)) { all = false; continue; }
    QFile::remove(target);
    if (!QFile::rename(next, target)) { all = false; continue; }
    if (!copy) QFile::remove(a.filePath(f));
  }
  if (!copy && all) {
    QStringList dirs;
    QDirIterator d(from, QDir::Dirs | QDir::Hidden | QDir::NoDotAndDotDot, QDirIterator::Subdirectories);
    while (d.hasNext()) dirs << d.next();
    std::sort(dirs.begin(), dirs.end(), std::greater<>());
    for (const QString& s : dirs) QDir().rmdir(s);
    QDir().rmdir(from);
  }
  return all;
}

}  // namespace project
