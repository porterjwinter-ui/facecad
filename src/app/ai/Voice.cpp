#include "Voice.hpp"

#include <QCoreApplication>
#include <QFileInfo>
#include <QPointer>
#include <QRegularExpression>
#include <QThreadPool>
#include <QTimer>

#include <whisper.h>

#define MA_NO_DECODING
#define MA_NO_ENCODING
#define MA_NO_GENERATION
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#define MA_NO_ENGINE
#include <miniaudio.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <thread>

namespace ai {
namespace {

constexpr double kLongest = 300;       // seconds of one recording

QString modelPath() {
  if (const QString p = qEnvironmentVariable("FACECAD_WHISPER_MODEL"); !p.isEmpty()) return p;
  const QString here = QCoreApplication::applicationDirPath();
  for (const QString& p : {here + "/whisper/ggml-base.en-q5_1.bin", here + "/../share/facecad/whisper/ggml-base.en-q5_1.bin",
                           here + "/../Resources/whisper/ggml-base.en-q5_1.bin"})
    if (QFileInfo::exists(p)) return p;
  return {};
}

// Read once and kept: it is a second's work, and a hundred megabytes nobody
// who never speaks should pay for.
struct Model {
  std::mutex lock;
  whisper_context* context = nullptr;
  ~Model() { if (context) whisper_free(context); }
};
Model& model() { static Model m; return m; }

}  // namespace

struct Voice::Microphone {
  ma_device          device{};
  bool               open = false;
  std::mutex         lock;
  std::vector<float> sound;
  std::atomic<float> loud{0};
  std::vector<float> played;          // instead of the device, a piece at each tick
  std::size_t        at = 0;

  ~Microphone() { close(); }
  void close() { if (open) { open = false; ma_device_uninit(&device); } }
  static void hear(ma_device* d, void*, const void* in, ma_uint32 frames) {
    static_cast<Microphone*>(d->pUserData)->take(static_cast<const float*>(in), frames);
  }
  void take(const float* f, ma_uint32 frames) {
    auto* self = this;
    float sum = 0;
    for (ma_uint32 i = 0; i < frames; ++i) sum += f[i] * f[i];
    self->loud = std::sqrt(sum / float(std::max<ma_uint32>(frames, 1)));
    const std::lock_guard<std::mutex> hold(self->lock);
    if (self->sound.size() < std::size_t(kLongest * kRate)) self->sound.insert(self->sound.end(), f, f + frames);
  }
};

Voice::Voice(QObject* parent) : QObject(parent) {
  myMeter = new QTimer(this);
  myMeter->setInterval(60);
  connect(myMeter, &QTimer::timeout, this, [this] {
    if (!myMic) return;
    if (!myMic->played.empty()) {
      const std::size_t n = std::min<std::size_t>(kRate / 8, myMic->played.size() - myMic->at);
      if (n) myMic->take(myMic->played.data() + myMic->at, ma_uint32(n));
      myMic->at += n;
    }
    // Speech is quiet as numbers go: decibels, from a hush to a raised voice.
    const double db = 20 * std::log10(std::max(1e-5f, myMic->loud.load()));
    emit level(std::clamp((db + 55) / 40, 0.0, 1.0));
    std::size_t n;
    { const std::lock_guard<std::mutex> hold(myMic->lock); n = myMic->sound.size(); }
    if (n >= std::size_t(kLongest * kRate)) stop();
  });
}

Voice::~Voice() = default;

bool Voice::available() { return !modelPath().isEmpty(); }

void Voice::start() {
  if (myListening || myWriting) return;
  if (!available()) { emit failed("The speech model is missing from this copy of facecad"); return; }
  myMic = std::make_unique<Microphone>();
  ma_device_config c = ma_device_config_init(ma_device_type_capture);
  c.capture.format = ma_format_f32;
  c.capture.channels = 1;
  c.sampleRate = kRate;
  c.dataCallback = &Microphone::hear;
  c.pUserData = myMic.get();
  if (ma_device_init(nullptr, &c, &myMic->device) != MA_SUCCESS) { myMic.reset(); emit failed("No microphone was found"); return; }
  myMic->open = true;
  if (ma_device_start(&myMic->device) != MA_SUCCESS) { myMic.reset(); emit failed("The microphone could not be opened"); return; }
  myListening = true;
  ++myTurn;
  myMeter->start();
  emit changed();
}

void Voice::start(std::vector<float> recording) {
  if (myListening || myWriting) return;
  myMic = std::make_unique<Microphone>();
  myMic->played = std::move(recording);
  myListening = true;
  ++myTurn;
  myMeter->start();
  emit changed();
}

void Voice::cancel() {
  ++myTurn;
  myMeter->stop();
  myMic.reset();
  myListening = myWriting = false;
  emit changed();
}

void Voice::stop() {
  if (!myListening) return;
  myMeter->stop();
  myMic->close();
  std::vector<float> sound = std::move(myMic->sound);
  myMic.reset();
  myListening = false;
  if (sound.size() < std::size_t(0.3 * kRate)) { emit changed(); emit failed("Nothing was heard"); return; }
  myWriting = true;
  emit changed();
  QThreadPool::globalInstance()->start([self = QPointer<Voice>(this), sound = std::move(sound), turn = myTurn] {
    QString why;
    const QString said = words(sound, &why);
    QMetaObject::invokeMethod(QCoreApplication::instance(), [self, said, why, turn] {
      if (!self || turn != self->myTurn) return;
      self->myWriting = false;
      emit self->changed();
      if (said.isEmpty()) emit self->failed(why.isEmpty() ? QString("Nothing was heard") : why);
      else emit self->heard(said);
    }, Qt::QueuedConnection);
  });
}

QString Voice::words(const std::vector<float>& given, QString* why) {
  // Given silence, Whisper writes something all the same: so it is not asked
  // unless a tenth of a second somewhere is as loud as a quiet voice.
  float most = 0;
  for (std::size_t i = 0; i + kRate / 10 <= given.size(); i += kRate / 10) {
    float sum = 0;
    for (std::size_t k = i; k < i + kRate / 10; ++k) sum += given[k] * given[k];
    most = std::max(most, std::sqrt(sum / (kRate / 10)));
  }
  if (most < 0.002f) return {};
  Model& m = model();
  const std::lock_guard<std::mutex> hold(m.lock);
  if (!m.context) {
    whisper_log_set([](ggml_log_level, const char*, void*) {}, nullptr);
    whisper_context_params c = whisper_context_default_params();
    c.use_gpu = false;
    m.context = whisper_init_from_file_with_params(modelPath().toUtf8().constData(), c);
    if (!m.context) { if (why) *why = "The speech model could not be read"; return {}; }
  }
  // It wants a second at least; a short word is given silence after it.
  std::vector<float> sound = given;
  if (sound.size() < std::size_t(1.2 * kRate)) sound.resize(std::size_t(1.2 * kRate), 0.0f);
  whisper_full_params p = whisper_full_default_params(WHISPER_SAMPLING_GREEDY);
  p.n_threads = std::clamp(int(std::thread::hardware_concurrency()) / 2, 1, 6);
  p.language = "en";
  p.no_timestamps = true;
  p.suppress_nst = true;
  p.print_progress = p.print_realtime = p.print_special = p.print_timestamps = false;
  // The words of the trade, so that they are what it hears.
  p.initial_prompt = "CAD instructions in millimetres: extrude, fillet, chamfer, shell, loft, sketch, constraint, M5 clearance hole, "
                     "counterbore, 60 by 40 by 8 mm.";
  if (whisper_full(m.context, p, sound.data(), int(sound.size())) != 0) { if (why) *why = "That could not be written down"; return {}; }
  QString out;
  for (int i = 0; i < whisper_full_n_segments(m.context); ++i) {
    // Below this it is making words out of noise.
    if (whisper_full_get_segment_no_speech_prob(m.context, i) > 0.8f) continue;
    out += QString::fromUtf8(whisper_full_get_segment_text(m.context, i));
  }
  // "[BLANK_AUDIO]", "(wind)": what it says of sounds that are not speech.
  static const QRegularExpression kNoise("\\[[^\\]]*\\]|\\([^)]*\\)");
  return out.remove(kNoise).simplified();
}

}  // namespace ai
