#include <QPainter>
#include <QImage>
#include "CommandRegistry.hpp"
#include "Icons.hpp"
#include "MainWindow.hpp"
#include "Qml.hpp"
#include "Preferences.hpp"
#include "SelfTest.hpp"
#include "Theme.hpp"
#include "ai/Mcp.hpp"

#include <QApplication>
#include <clocale>
#include <QDir>
#include <QSurfaceFormat>

#include <cstdio>
#include <string>

void registerMoreIcons();
void registerLineIcons();

int main(int argc, char** argv) {
  // Started by an AI's own program to reach the window that is open: a pipe,
  // with no window and nothing of the rest of this.
  if (argc == 3 && std::string(argv[1]) == "--mcp") {
    QCoreApplication pipe(argc, argv);
    return ai::relay(QString::fromLocal8Bit(argv[2]));
  }
  // OCCT here is a GLX build, so the window must be an X window (XWayland on a
  // Wayland desktop) and Qt must make its GL context through GLX.
#if defined(__linux__)
  qputenv("QT_QPA_PLATFORM", "xcb");
  qputenv("QT_XCB_GL_INTEGRATION", "xcb_glx");
#endif
  // (Not Linux: there is no X to insist on. Windows and macOS each have one
  // window system and one way to an OpenGL context -- WGL, NSOpenGL -- which
  // is the one their OCCT is built for and the one Qt uses unasked.)

#if defined(__APPLE__)
  // Opened from the Finder a program is given only the system's own folders to
  // find others in. An AI's program, and what it runs, are in these.
  QByteArray path = qgetenv("PATH");
  for (const QByteArray& in : {QByteArray("/opt/homebrew/bin"), QByteArray("/usr/local/bin"), qgetenv("HOME") + "/.local/bin"})
    if (!(":" + path + ":").contains(":" + in + ":")) path += ":" + in;
  qputenv("PATH", path);
#endif

  QSurfaceFormat fmt;
  fmt.setDepthBufferSize(24);
  fmt.setStencilBufferSize(8);
#if !defined(__APPLE__)
  fmt.setSamples(4);
#endif
  // (On macOS not for the window as a whole, which only puts together what is
  // drawn already: the software OpenGL of a Mac without a graphics card stops
  // the program over it. The canvas and the cards ask for it themselves.)
  fmt.setProfile(QSurfaceFormat::CompatibilityProfile);
  QSurfaceFormat::setDefaultFormat(fmt);
  QCoreApplication::setAttribute(Qt::AA_UseDesktopOpenGL);

  qml::prepare();
  QApplication app(argc, argv);
  // Qt has just switched the C library to the user's locale. Numbers in
  // files, expressions and the kernel's own readers and writers use '.',
  // everywhere, or a design saved in Germany cannot be opened anywhere.
  std::setlocale(LC_NUMERIC, "C");
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--selftest" || arg == "--shot") {
      // Tests run on default preferences, in a file of their own: never the
      // user's, and never what a previous run left behind.
      // And never another run's: two of these at once shared one folder,
      // each emptying it under the other and counting the other's autosaves
      // as its own. Everything a run writes goes under a temporary folder
      // that is this process's alone (QDir::tempPath() follows TMPDIR).
      const QString own = QDir::tempPath() + "/facecad-run-" + QString::number(QCoreApplication::applicationPid());
      QDir(own).removeRecursively();
      QDir().mkpath(own);
      qputenv("TMPDIR", own.toUtf8());
      const QString dir = QDir::tempPath() + "/facecad-selftest";
      QDir(dir).removeRecursively();
      QDir().mkpath(dir);
      qputenv("FACECAD_PREFS", (dir + "/prefs.ini").toUtf8());
    }
  }
  // Light or dark to begin with is chosen here, before any widget is made: the
  // preference, or dark whatever it says when FACECAD_DARK=1 (for pictures of
  // it). After that it is changed from Settings or Preferences, at once
  // (MainWindow::setDarkMode).
  prefs().load();
  theme::setDark(prefs().darkMode || qEnvironmentVariableIntValue("FACECAD_DARK") == 1);
  theme::apply(app);
  registerMoreIcons();
  registerLineIcons();     // last: the line set is the one that is shown
#if defined(__APPLE__)
  // Menus there leave icons out unless told. (The app's own is in its bundle.)
  QCoreApplication::setAttribute(Qt::AA_DontShowIconsInMenus, false);
#else
  QIcon mark;
  for (int px : {16, 24, 32, 48, 64, 128, 256}) mark.addPixmap(icons::appMark(px));
  app.setWindowIcon(mark);
#endif

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--icons" && i + 1 < argc) {
      // A contact sheet of every command's icon, at 32 and 16 px, labelled:
      // how the icons are checked by eye.
      cmd::registerAll();
      QStringList names;
      for (const cmd::Def& d : cmd::Registry::instance().all())
        if (!names.contains(d.iconName())) names << d.iconName();
      const int cols = 8, cw = 150, ch = 64;
      QImage sheet(cols * cw, int((names.size() + cols - 1) / cols) * ch, QImage::Format_ARGB32);
      sheet.fill(QColor(theme::kSurface));
      QPainter p(&sheet);
      p.setPen(QColor(theme::kText));
      QFont f = p.font();
      f.setPixelSize(10);
      p.setFont(f);
      for (int k = 0; k < names.size(); ++k) {
        const int x = (k % cols) * cw, y = (k / cols) * ch;
        p.drawPixmap(x + 6, y + 6, icons::get(names[k], 32).pixmap(32, 32));
        p.drawPixmap(x + 46, y + 14, icons::get(names[k], 16).pixmap(16, 16));
        p.drawText(QRect(x + 4, y + 42, cw - 8, 20), Qt::AlignLeft | Qt::TextSingleLine, names[k]);
      }
      p.end();
      return sheet.save(QString::fromLocal8Bit(argv[i + 1])) ? 0 : 1;
    }
    if (arg == "--mark" && i + 1 < argc)      // the picture facecad.icns is made from
      return icons::appMark(1024, 0.1).save(QString::fromLocal8Bit(argv[i + 1])) ? 0 : 1;
    if (arg == "--selftest") {
      const int failed = selfTest() ? 1 : 0;
      // The run's own temporary folder goes with it.
      if (QDir::tempPath().contains("/facecad-run-")) QDir(QDir::tempPath()).removeRecursively();
      return failed;
    }
    if (arg == "--shot" && i + 1 < argc) return selfShot(argv[i + 1]);
    if (arg == "--help") {
      std::printf("facecad [design.facecad]\n"
                  "  --selftest      run the end-to-end test of the whole workflow\n"
                  "  --shot DIR      write pictures of the main screens into DIR\n");
      return 0;
    }
  }

  MainWindow w;
  w.show();
  for (int i = 1; i < argc; ++i)
    if (argv[i][0] != '-') { w.openFile(QString::fromLocal8Bit(argv[i])); break; }
  return app.exec();
}
