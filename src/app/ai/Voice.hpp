// Speech, written down on this computer.
//
// Whisper is built into the app (third_party/whisper) and its model comes with
// it, so there is nothing to install and nothing said is sent anywhere. The
// microphone is open only between start() and stop().
#pragma once

#include <QObject>
#include <QString>

#include <memory>
#include <vector>

class QTimer;

namespace ai {

class Voice : public QObject {
  Q_OBJECT
public:
  explicit Voice(QObject* parent = nullptr);
  ~Voice() override;

  // Whether the model is where it should be.
  static bool available();
  void start();
  // For tests: the same with a recording played, quickly, in place of the
  // microphone, which is not opened.
  void start(std::vector<float> recording);
  // Close the microphone and write down what was said: heard() follows, or
  // failed().
  void stop();
  // Close it and forget what was said.
  void cancel();
  bool listening() const { return myListening; }
  bool writing() const { return myWriting; }

  // The words in 16 kHz mono sound. Slow: not for the main thread.
  static QString words(const std::vector<float>& sound, QString* why);
  static constexpr int kRate = 16000;

signals:
  // How loud it is now, 0 to 1, a few times a second.
  void level(double loud);
  void changed();
  void heard(QString words);
  void failed(QString why);

private:
  struct Microphone;
  std::unique_ptr<Microphone> myMic;
  QTimer* myMeter = nullptr;
  bool    myListening = false, myWriting = false;
  int     myTurn = 0;            // which recording the words being written belong to
};

}  // namespace ai
