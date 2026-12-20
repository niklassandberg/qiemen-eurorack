// A whole Stages module for functional tests.
//
// This runs the real firmware: stages.cc (Init(), FillBuffer(), Process(),
// ProcessOuroboros(), ProcessEnvelopes(), SysTick_Handler()), ui.cc,
// chain_state.cc, cv_reader.cc, settings.cc and everything they use. Only the
// hardware drivers are replaced (stub/hardware/): the test sets the sliders,
// pots, CV and gate jacks and presses the buttons on test_hw::panel, and
// reads back the LEDs and the DAC output. The flash is in memory
// (stub/common/) and outlives a power cycle.
//
// Time runs like on the module: the DAC asks for 2 samples at a time at
// 31.25 kHz (which also reads the gate inputs, and the pots, sliders and CVs
// once per 8-sample block), the main loop renders whole blocks, and the
// SysTick (buttons, LEDs, settings save) runs at 1 kHz.

#ifndef STAGES_TEST_FUNCTIONAL_MODULE_H_
#define STAGES_TEST_FUNCTIONAL_MODULE_H_

#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <vector>

#include "stages/chain_state.h"
#include "stages/cv_reader.h"
#include "stages/drivers/dac.h"
#include "stages/drivers/gate_inputs.h"
#include "stages/drivers/serial_link.h"
#include "stages/envelope_mode.h"
#include "stages/factory_test.h"
#include "stages/io_buffer.h"
#include "stages/oscillator.h"
#include "stages/segment_generator.h"
#include "stages/settings.h"
#include "stages/ui.h"
#include "stmlib/dsp/hysteresis_quantizer.h"
#include "stmlib/system/storage.h"
#include "stmlib/system/system_clock.h"
#include "stmlib/utils/gate_flags.h"
#include "stmlib/utils/random.h"
#include "test_panel.h"

// The firmware's globals and functions, defined in stages.cc.
extern stages::ChainState chain_state;
extern stages::CvReader cv_reader;
extern stages::Dac dac;
extern stages::FactoryTest factory_test;
extern stmlib::GateFlags no_gate[stages::kBlockSize];
extern stages::GateInputs gate_inputs;
extern stmlib::HysteresisQuantizer2
    note_quantizer[stages::kNumChannels + stages::kMaxNumSegments];
extern stages::SegmentGenerator segment_generator[stages::kNumChannels];
extern stages::Oscillator oscillator[stages::kNumChannels];
extern stages::IOBuffer io_buffer;
extern stages::EnvelopeMode eg_mode;
extern stages::SerialLink left_link;
extern stages::SerialLink right_link;
extern stages::Settings settings;
extern stages::Ui ui;
extern stages::SegmentGenerator::Output out[stages::kBlockSize];
extern float this_channel[stages::kBlockSize];
extern float sum[stages::kBlockSize];
extern float channel_amplitude[stages::kNumChannels];
extern float channel_envelope[stages::kNumChannels];
extern float previous_amplitude[stages::kNumChannels];

void Init();
void Process(stages::IOBuffer::Block* block, size_t size);
void ProcessEnvelopes(stages::IOBuffer::Block* block, size_t size);
void ProcessOuroboros(stages::IOBuffer::Block* block, size_t size);
extern "C" void SysTick_Handler();

namespace module_test {

using namespace stages;

typedef stmlib::ChunkStorage<0x08004000, 0x08008000, PersistentData, State>
    Flash;

const float kSampleRateHz = 31250.0f;
const int kChannels = 6;  // kNumChannels, as an int
const int kNumLeds = 2 * kChannels;

inline size_t Samples(float seconds) {
  return static_cast<size_t>(seconds * kSampleRateHz + 0.5f);
}

typedef std::array<float, kNumChannels> Frame;
typedef std::array<uint32_t, kNumLeds> LedFrame;
typedef std::function<bool(uint32_t)> GateFn;

// The outputs (in volts, one Frame per sample) and the LEDs (one LedFrame per
// millisecond) over some time.
struct Recording {
  std::vector<Frame> volts;
  std::vector<LedFrame> leds;

  size_t size() const { return volts.size(); }
  float at(size_t i, int ch) const { return volts[i][ch]; }
  float last(int ch) const { return volts.back()[ch]; }

  // A part of the recording, in seconds from its start.
  Recording Slice(float from, float to) const {
    Recording r;
    size_t a = std::min(Samples(from), volts.size());
    size_t b = std::min(Samples(to), volts.size());
    r.volts.assign(volts.begin() + a, volts.begin() + b);
    size_t la = std::min(static_cast<size_t>(from * 1000.0f), leds.size());
    size_t lb = std::min(static_cast<size_t>(to * 1000.0f), leds.size());
    r.leds.assign(leds.begin() + la, leds.begin() + lb);
    return r;
  }

  float Min(int ch) const {
    float m = volts[0][ch];
    for (const Frame& f : volts) m = std::min(m, f[ch]);
    return m;
  }
  float Max(int ch) const {
    float m = volts[0][ch];
    for (const Frame& f : volts) m = std::max(m, f[ch]);
    return m;
  }
  float Mean(int ch) const {
    double s = 0.0;
    for (const Frame& f : volts) s += f[ch];
    return static_cast<float>(s / volts.size());
  }
  float Rms(int ch) const {
    double m = Mean(ch);
    double s = 0.0;
    for (const Frame& f : volts) s += (f[ch] - m) * (f[ch] - m);
    return static_cast<float>(std::sqrt(s / volts.size()));
  }

  // Frequency (Hz) from the upward crossings of the midpoint between the
  // min and the max, using the first and last crossing.
  float Frequency(int ch) const {
    const float mid = 0.5f * (Min(ch) + Max(ch));
    const float hysteresis = 0.1f * (Max(ch) - Min(ch));
    long first = -1;
    long last = -1;
    int cycles = 0;
    bool low = volts[0][ch] < mid;
    for (size_t i = 1; i < volts.size(); ++i) {
      float v = volts[i][ch];
      if (low && v > mid) {
        if (first < 0) {
          first = i;
        } else {
          ++cycles;
          last = i;
        }
        low = false;
      } else if (!low && v < mid - hysteresis) {
        low = true;
      }
    }
    if (cycles == 0) return 0.0f;
    return cycles * kSampleRateHz / (last - first);
  }

  // Amplitude of the frequency component f (Hz), by correlation.
  float Component(int ch, float f) const {
    double re = 0.0;
    double im = 0.0;
    const double w = 2.0 * M_PI * f / kSampleRateHz;
    for (size_t i = 0; i < volts.size(); ++i) {
      re += volts[i][ch] * std::cos(w * i);
      im += volts[i][ch] * std::sin(w * i);
    }
    return static_cast<float>(2.0 * std::sqrt(re * re + im * im) /
                              volts.size());
  }

  // Fraction of the milliseconds during which an LED shows `color`.
  float LedFraction(int led, uint32_t color) const {
    if (leds.empty()) return 0.0f;
    size_t n = 0;
    for (const LedFrame& l : leds) n += l[led] == color;
    return static_cast<float>(n) / leds.size();
  }
  // Fraction of the milliseconds during which an LED is lit (any color).
  float LedOn(int led) const { return 1.0f - LedFraction(led, LED_COLOR_OFF); }

  // How fast an LED pulses (Hz). The LEDs are dimmed by a 16 ms PWM cycle,
  // so the brightness is the fraction of each 16 ms window during which the
  // LED is lit; this counts the cycles of that brightness.
  float LedPulseRate(int led) const {
    std::vector<float> brightness;
    for (size_t i = 0; i + 16 <= leds.size(); i += 16) {
      int on = 0;
      for (size_t j = i; j < i + 16; ++j) on += leds[j][led] != LED_COLOR_OFF;
      brightness.push_back(on / 16.0f);
    }
    long first = -1;
    long last = -1;
    int cycles = 0;
    bool low = brightness.empty() || brightness[0] < 0.5f;
    for (size_t i = 1; i < brightness.size(); ++i) {
      if (low && brightness[i] > 0.6f) {
        if (first < 0) {
          first = i;
        } else {
          ++cycles;
          last = i;
        }
        low = false;
      } else if (!low && brightness[i] < 0.4f) {
        low = true;
      }
    }
    if (cycles == 0) return 0.0f;
    return cycles * 1000.0f / (16.0f * (last - first));
  }
};

inline const int kTypeLed[kNumChannels] = { 0, 1, 2, 3, 4, 5 };
inline const int kSliderLed[kNumChannels] = { 6, 7, 8, 9, 10, 11 };

// Writes the flash of a calibrated module (as it leaves the factory test)
// with the given mode and segment configurations.
inline void FactoryFlash(MultiMode mode, const uint16_t* config = nullptr) {
  Flash::Erase();
  Flash::Flash* f = Flash::flash();
  for (size_t i = 0; i < kNumChannels; ++i) {
    ChannelCalibrationData* c = &f->persistent_data.channel_calibration_data[i];
    c->dac_offset = 32768.0f;
    c->dac_scale = -32263.0f;
    c->adc_offset = 0.0f;
    c->adc_scale = -1.0f;
    f->state_data.segment_configuration[i] = config ? config[i] : 0;
  }
  f->state_data.multimode = mode;
  f->formatted = true;
}

inline const State& FlashState() { return Flash::flash()->state_data; }
inline int FlashWrites() { return Flash::flash()->num_state_writes; }

template<typename T>
void Zero(T& x) {
  memset(static_cast<void*>(&x), 0, sizeof(x));
}

class Module {
 public:
  Module() : now_(0), ms_(0.0) { test_hw::panel.Reset(); }

  // Powers the module on: every global starts at zero, like on the MCU, and
  // Init() runs. The panel (knobs, cables) and the flash are left as they are.
  void PowerOn() {
    Zero(chain_state);
    Zero(cv_reader);
    Zero(dac);
    Zero(factory_test);
    Zero(no_gate);
    Zero(gate_inputs);
    Zero(note_quantizer);
    Zero(segment_generator);
    Zero(oscillator);
    Zero(io_buffer);
    Zero(eg_mode);
    Zero(left_link);
    Zero(right_link);
    Zero(settings);
    Zero(ui);
    Zero(out);
    Zero(this_channel);
    Zero(sum);
    Zero(channel_amplitude);
    Zero(channel_envelope);
    Zero(previous_amplitude);
    Zero(stmlib::system_clock);
    stmlib::Random::Seed(0x21);  // its static initializer

    test_hw::panel.dac_output.clear();
    for (int i = 0; i < 2; ++i) test_hw::panel.rx[i].clear();
    now_ = 0;
    ms_ = 0.0;
    ::Init();
  }

  // Powers on and waits until the module is fully up. In the segment
  // generator modes that is 2.05 s of neighbour discovery, then another
  // 2.05 s during which every gate input still counts as patched (the chain
  // treats them as "just unplugged", see kUnpatchedInputDelay).
  void Boot() {
    PowerOn();
    Run(4.3f);
  }

  // Runs the module for `seconds` and records its outputs and LEDs.
  Recording Run(float seconds) {
    Recording r;
    const size_t n = Samples(seconds);
    const size_t block = dac.block_size();
    const double ms_per_sample = 1000.0 / kSampleRateHz;
    test_hw::panel.dac_output.clear();
    for (size_t i = 0; i < n; i += block) {
      test_hw::panel.now = now_;
      dac.Fill(0);  // the DMA interrupt
      now_ += block;
      MainLoop();
      ms_ += block * ms_per_sample;
      while (ms_ >= 1.0) {
        ms_ -= 1.0;
        ::SysTick_Handler();
        r.leds.push_back(Leds());
      }
      if (on_tick_) on_tick_();
    }
    for (const test_hw::DacFrame& codes : test_hw::panel.dac_output) {
      Frame f;
      for (size_t ch = 0; ch < kNumChannels; ++ch) {
        const ChannelCalibrationData& c = settings.calibration_data(ch);
        f[ch] = 8.0f * (codes[ch] - c.dac_offset) / c.dac_scale;
      }
      r.volts.push_back(f);
    }
    test_hw::panel.dac_output.clear();
    return r;
  }

  // The panel.
  void Slider(int ch, float v) { test_hw::panel.slider[ch] = v; }
  void Pot(int ch, float v) { test_hw::panel.pot[ch] = v; }
  void Cv(int ch, float volts) { test_hw::panel.cv_volts[ch] = volts; }
  void Press(int ch) { test_hw::panel.button[ch] = true; }
  void Release(int ch) { test_hw::panel.button[ch] = false; }
  void Patch(int ch, GateFn gate) {
    test_hw::panel.patched[ch] = true;
    test_hw::panel.gate[ch] = gate;
  }
  void Unpatch(int ch) {
    test_hw::panel.patched[ch] = false;
    test_hw::panel.gate[ch] = [](uint32_t) { return false; };
  }

  void Tap(int ch) {
    Press(ch);
    Run(0.1f);
    Release(ch);
    Run(0.05f);
  }
  void LongPress(int ch, float seconds = 1.0f) {
    Press(ch);
    Run(seconds);
    Release(ch);
    Run(0.05f);
  }
  // Holds a button, moves its slider to `to`, releases the button, and puts
  // the slider back where it was (the setting is where the slider was when
  // the button was released).
  void HoldAndMoveSlider(int ch, float to) {
    const float from = test_hw::panel.slider[ch];
    HoldAndSetSlider(ch, to);
    Slider(ch, from);
    Run(0.05f);
  }
  // Holds a button and leaves its slider at `to`.
  void HoldAndSetSlider(int ch, float to) {
    Press(ch);
    Run(0.05f);
    Slider(ch, to);
    Run(0.2f);
    Release(ch);
    Run(0.05f);
  }
  // Holds a button and wiggles its pot (and puts it back).
  void HoldAndWigglePot(int ch) {
    const float from = test_hw::panel.pot[ch];
    Press(ch);
    Run(0.05f);
    Pot(ch, from > 0.5f ? from - 0.3f : from + 0.3f);
    Run(0.3f);
    Pot(ch, from);
    Run(0.3f);
    Release(ch);
    Run(0.05f);
  }

  // Patched gate signals, in samples from now.
  GateFn Clock(float hz, float width = 0.005f) const {
    const uint32_t start = now_;
    const uint32_t period = static_cast<uint32_t>(kSampleRateHz / hz);
    const uint32_t w = Samples(width);
    return [=](uint32_t t) { return t >= start && (t - start) % period < w; };
  }
  GateFn GateAt(float from, float length) const {
    const uint32_t a = now_ + Samples(from);
    const uint32_t b = a + Samples(length);
    return [=](uint32_t t) { return t >= a && t < b; };
  }
  static GateFn High() { return [](uint32_t) { return true; }; }
  static GateFn Low() { return [](uint32_t) { return false; }; }

  uint32_t now() const { return now_; }

  // Called after every DAC transfer (e.g. to exchange serial packets with a
  // neighbouring module).
  void set_on_tick(std::function<void()> f) { on_tick_ = f; }

  static LedFrame Leds() {
    LedFrame l;
    for (int i = 0; i < kNumLeds; ++i) l[i] = test_hw::panel.leds[i];
    return l;
  }

 private:
  // The body of the main loop in stages.cc's main(), which never returns.
  static void MainLoop() {
    if (factory_test.running()) {
      io_buffer.Process(&FactoryTest::ProcessFn);
    } else if (
        chain_state.status() == ChainState::CHAIN_DISCOVERING_NEIGHBORS
        || chain_state.status() == ChainState::CHAIN_REINITIALIZING) {
      io_buffer.Process(&::Process);
    } else {
      switch ((MultiMode) settings.state().multimode) {
        case MULTI_MODE_SIX_IDENTICAL_EGS:
        case MULTI_MODE_SIX_INDEPENDENT_EGS:
          io_buffer.Process(&::ProcessEnvelopes);
          break;
        case MULTI_MODE_OUROBOROS:
        case MULTI_MODE_OUROBOROS_ALTERNATE:
          io_buffer.Process(&::ProcessOuroboros);
          break;
        default:
          io_buffer.Process(&::Process);
          break;
      }
    }
  }

  uint32_t now_;
  double ms_;
  std::function<void()> on_tick_;
};

}  // namespace module_test

#endif  // STAGES_TEST_FUNCTIONAL_MODULE_H_
