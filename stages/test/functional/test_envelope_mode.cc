// Functional tests for the two DAHDSR envelope modes of the bipolar firmware:
// six identical envelopes and six independent envelopes.
//
// The module is put together like stages.cc does it: the real Settings,
// EnvelopeMode and EnvelopeManager (zeroed like globals, then Init()), one
// ProcessEnvelopes() call per 8-sample block and Settings::PollSave() once per
// millisecond (the SysTick). Only the hardware is replaced: the flash is in
// memory (stub/common/stmlib/system/storage.h) and the buttons and LEDs are
// in a test Ui (stub/eg/stages/ui.h). The tests only use the panel (sliders,
// pots, buttons, gate inputs) and look at the outputs, the LEDs and the flash.
//
// Output levels are read back from the DAC codes: 0.0 is 0 V, 1.0 is 8 V.

#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <new>
#include <vector>

#include "stages/envelope_mode.h"
#include "stages/io_buffer.h"
#include "stages/settings.h"
#include "stages/test/unit/unit_test.h"
#include "stages/ui.h"
#include "stmlib/system/storage.h"
#include "stmlib/utils/gate_flags.h"

using namespace stages;
using namespace stmlib;

namespace {

typedef ChunkStorage<0x08004000, 0x08008000, PersistentData, State> Flash;

const float kSampleRateHz = 31250.0f;

size_t Seconds(float s) {
  return static_cast<size_t>(s * kSampleRateHz);
}

// The firmware's objects are globals, so everything Init() does not set is 0.
// The memory is zeroed after the constructor: zeroing it before would be a
// dead store that the compiler may remove (-flifetime-dse). The constructors
// of these classes set nothing but zeros, so the result is the same state.
template<typename T>
class Global {
 public:
  Global() {
    object_ = new (storage_) T();
    memset(static_cast<void*>(object_), 0, sizeof(T));
  }
  ~Global() { object_->~T(); }
  T* get() { return object_; }
  T* operator->() { return object_; }
  const T* operator->() const { return object_; }

 private:
  alignas(T) unsigned char storage_[sizeof(T)];
  T* object_;
};

typedef std::function<bool(size_t)> GateFn;

GateFn GateHigh(size_t start, size_t length) {
  return [=](size_t t) { return t >= start && t < start + length; };
}

GateFn Low() {
  return [](size_t) { return false; };
}

typedef std::array<float, kNumChannels> Frame;
typedef std::vector<Frame> Frames;

// A Stages module in one of the envelope modes.
class Module {
 public:
  // Powers the module on. The flash keeps what was saved before, so creating
  // a second Module is a power cycle.
  explicit Module(MultiMode mode) {
    settings_->Init();
    if (settings_->state().multimode != mode) {
      // As if the mode had been picked with a 5 s button press earlier.
      settings_->mutable_state()->multimode = mode;
      settings_->SaveStateWithDebounce();
    }
    eg_mode_->Init(settings_.get());
    eg_mode_->SetUI(&ui_);

    memset(static_cast<void*>(&block_), 0, sizeof(block_));
    for (size_t ch = 0; ch < kNumChannels; ++ch) {
      gate_[ch] = Low();
      previous_flags_[ch] = GATE_FLAG_LOW;
    }
    now_ = 0;
    ms_ = 0.0;
  }

  // The 0.5 s after power on during which gates are ignored.
  void WarmUp() { Run(Seconds(0.6f)); }

  // A slider without anything patched in its CV input.
  void set_slider(int ch, float value) {
    block_.slider[ch] = value;
    block_.cv_slider[ch] = value;
  }
  void set_pot(int ch, float value) { block_.pot[ch] = value; }

  void Patch(int ch, GateFn gate) {
    block_.input_patched[ch] = true;
    gate_[ch] = gate;
  }
  void Unpatch(int ch) {
    block_.input_patched[ch] = false;
    gate_[ch] = Low();
  }

  void Press(int ch) { ui_.mutable_switches()->set_pressed(ch, true); }
  void Release(int ch) { ui_.mutable_switches()->set_pressed(ch, false); }
  void Tap(int ch) {
    Press(ch);
    Run(Seconds(0.05f));
    Release(ch);
    Run(Seconds(0.01f));
  }
  void LongPress(int ch) {
    Press(ch);
    Run(Seconds(0.7f));
    Release(ch);
    Run(Seconds(0.01f));
  }

  size_t now() const { return now_; }
  const Ui& ui() const { return ui_; }

  // Runs for at least `samples` samples and returns the output levels.
  Frames Run(size_t samples) {
    Frames frames;
    while (frames.size() < samples) {
      for (size_t ch = 0; ch < kNumChannels; ++ch) {
        for (size_t i = 0; i < kBlockSize; ++i) {
          GateFlags f = block_.input_patched[ch]
              ? ExtractGateFlags(previous_flags_[ch], gate_[ch](now_ + i))
              : GATE_FLAG_LOW;
          block_.input[ch][i] = previous_flags_[ch] = f;
        }
      }
      eg_mode_->ProcessEnvelopes(&block_, kBlockSize);
      for (size_t i = 0; i < kBlockSize; ++i) {
        Frame frame;
        for (size_t ch = 0; ch < kNumChannels; ++ch) {
          frame[ch] = Level(ch, block_.output[ch][i]);
        }
        frames.push_back(frame);
      }
      now_ += kBlockSize;

      // SysTick: 1 kHz.
      ms_ += 1000.0 * kBlockSize / kSampleRateHz;
      while (ms_ >= 1.0) {
        settings_->PollSave();
        ms_ -= 1.0;
      }
    }
    return frames;
  }

 private:
  float Level(size_t ch, uint16_t code) const {
    const ChannelCalibrationData& c = settings_->calibration_data(ch);
    return (static_cast<float>(code) - c.dac_offset) / c.dac_scale;
  }

  Global<Settings> settings_;
  Global<EnvelopeMode> eg_mode_;
  Ui ui_;
  IOBuffer::Block block_;
  GateFn gate_[kNumChannels];
  GateFlags previous_flags_[kNumChannels];
  size_t now_;
  double ms_;
};

float Max(const Frames& f, int ch, size_t from = 0, size_t to = 0) {
  if (!to) to = f.size();
  float m = f[from][ch];
  for (size_t i = from; i < to; ++i) m = std::max(m, f[i][ch]);
  return m;
}

// Number of times an output rises through 90 %.
int Peaks(const Frames& f, int ch) {
  int peaks = 0;
  bool high = f[0][ch] > 0.9f;
  for (size_t i = 1; i < f.size(); ++i) {
    if (!high && f[i][ch] > 0.9f) {
      ++peaks;
      high = true;
    } else if (high && f[i][ch] < 0.1f) {
      high = false;
    }
  }
  return peaks;
}

// A typical envelope on the sliders: no delay, attack, no hold, decay,
// sustain at 50 %, release; linear curves.
void SetTypicalSliders(Module* m) {
  const float sliders[kNumChannels] = { 0.0f, 0.4f, 0.0f, 0.4f, 0.5f, 0.4f };
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    m->set_slider(ch, sliders[ch]);
    m->set_pot(ch, ch == 4 ? 0.0f : 0.5f);  // pot 5: no minimum sustain
  }
}

// Sets all six sliders (delay, attack, hold, decay, sustain, release).
void SetSliders(Module* m, float d, float a, float h, float dc, float s,
                float r) {
  const float sliders[kNumChannels] = { d, a, h, dc, s, r };
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    m->set_slider(ch, sliders[ch]);
  }
}

}  // namespace

// --- Six identical envelopes -----------------------------------------------

UT_TEST(GatesAreIgnoredWhileWarmingUp) {
  Flash::Erase();
  Module m(MULTI_MODE_SIX_IDENTICAL_EGS);
  SetTypicalSliders(&m);
  m.Patch(0, GateHigh(0, Seconds(5.0f)));
  Frames f = m.Run(Seconds(0.5f));
  UT_ASSERT_EQ(Max(f, 0), 0.0f);
  f = m.Run(Seconds(1.0f));
  UT_ASSERT_TRUE(Max(f, 0) > 0.99f);
  return 0;
}

UT_TEST(IdenticalEnvelopesFollowTheSlidersAndOneGate) {
  // One gate into input 1 plays all six envelopes (unpatched inputs are
  // normalled to the one on their left); all six are the same envelope.
  Flash::Erase();
  Module m(MULTI_MODE_SIX_IDENTICAL_EGS);
  SetTypicalSliders(&m);
  m.WarmUp();
  m.Patch(0, GateHigh(m.now(), Seconds(2.0f)));
  Frames f = m.Run(Seconds(4.0f));

  for (const Frame& frame : f) {
    for (size_t ch = 1; ch < kNumChannels; ++ch) {
      UT_ASSERT_EQ(frame[ch], frame[0]);
    }
  }
  UT_ASSERT_EQ(f[0][0], 0.0f);
  UT_ASSERT_TRUE(Max(f, 0) > 0.99f);                         // attack
  UT_ASSERT_FLOAT_EQ(f[Seconds(1.9f)][0], 0.5f, 0.005f);     // sustain
  UT_ASSERT_FLOAT_EQ(f[Seconds(3.9f)][0], 0.0f, 0.005f);     // released
  return 0;
}

UT_TEST(PatchedGateBreaksTheNormalisation) {
  Flash::Erase();
  Module m(MULTI_MODE_SIX_IDENTICAL_EGS);
  SetTypicalSliders(&m);
  m.WarmUp();
  m.Patch(0, GateHigh(m.now(), Seconds(5.0f)));
  m.Patch(3, Low());
  Frames f = m.Run(Seconds(1.0f));
  for (int ch = 0; ch < 3; ++ch) UT_ASSERT_TRUE(Max(f, ch) > 0.99f);
  for (int ch = 3; ch < 6; ++ch) UT_ASSERT_EQ(Max(f, ch), 0.0f);
  return 0;
}

UT_TEST(IdenticalButtonsTriggerTheirEnvelopeManually) {
  // Nothing patched: holding button 3 plays envelope 3, and through the
  // normalisation 4, 5 and 6, but not 1 and 2.
  Flash::Erase();
  Module m(MULTI_MODE_SIX_IDENTICAL_EGS);
  SetTypicalSliders(&m);
  m.WarmUp();
  m.Press(2);
  Frames f = m.Run(Seconds(1.0f));
  m.Release(2);
  UT_ASSERT_EQ(Max(f, 0), 0.0f);
  UT_ASSERT_EQ(Max(f, 1), 0.0f);
  for (int ch = 2; ch < 6; ++ch) UT_ASSERT_TRUE(Max(f, ch) > 0.99f);
  return 0;
}

UT_TEST(IdenticalSliderLedsShowWhichStagesAreOn) {
  Flash::Erase();
  Module m(MULTI_MODE_SIX_IDENTICAL_EGS);
  SetTypicalSliders(&m);
  m.WarmUp();
  m.Run(kBlockSize);
  const bool expected[kNumChannels] = { false, true, false, true, true, true };
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    UT_ASSERT_EQ(m.ui().slider_led(ch), expected[ch]);
  }
  // Add a delay. The LEDs are updated before the sliders are read, so the
  // change shows on the next block.
  m.set_slider(0, 0.3f);
  m.Run(2 * kBlockSize);
  UT_ASSERT_TRUE(m.ui().slider_led(0));
  return 0;
}

UT_TEST(IdenticalModeDoesNotWriteTheFlash) {
  // The identical envelopes always follow the panel, so moving the sliders
  // must not wear the flash.
  Flash::Erase();
  { Module boot(MULTI_MODE_SIX_IDENTICAL_EGS); boot.Run(Seconds(2.0f)); }
  const int writes = Flash::flash()->num_state_writes;

  Module m(MULTI_MODE_SIX_IDENTICAL_EGS);
  SetTypicalSliders(&m);
  m.WarmUp();
  for (int i = 0; i < 10; ++i) {
    m.set_slider(1, 0.1f * i);
    m.Run(Seconds(0.3f));
  }
  m.Run(Seconds(2.0f));
  UT_ASSERT_EQ(Flash::flash()->num_state_writes, writes);
  return 0;
}

// --- Six independent envelopes ---------------------------------------------

namespace {

// Powers on a fresh module in independent mode with all sliders and pots in
// the middle and a gate that plays all six envelopes (input 1, normalled).
Module* NewIndependent() {
  Module* m = new Module(MULTI_MODE_SIX_INDEPENDENT_EGS);
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    m->set_slider(ch, 0.5f);
    m->set_pot(ch, 0.0f);
  }
  m->WarmUp();
  return m;
}

// Holds the gate of all six envelopes for a while and returns the level each
// one sustains at.
Frame Sustains(Module* m) {
  m->Patch(0, GateHigh(m->now(), Seconds(10.0f)));
  Frames f = m->Run(Seconds(8.0f));
  m->Unpatch(0);
  m->Run(Seconds(8.0f));
  return f.back();
}

}  // namespace

UT_TEST(IndependentSlidersStartDisabledAndOnlySetTheSelectedEnvelope) {
  Flash::Erase();
  Module* m = NewIndependent();
  m->Run(kBlockSize);
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    UT_ASSERT_TRUE(!m->ui().slider_led(ch));
  }

  // Moving the sustain slider enables it, for envelope 1 only.
  m->set_slider(4, 0.75f);
  m->Run(kBlockSize);
  UT_ASSERT_TRUE(m->ui().slider_led(4));
  UT_ASSERT_TRUE(!m->ui().slider_led(3));

  Frame s = Sustains(m);
  UT_ASSERT_FLOAT_EQ(s[0], 0.75f, 0.01f);
  for (size_t ch = 1; ch < kNumChannels; ++ch) {
    UT_ASSERT_TRUE(s[ch] < 0.01f);
  }
  delete m;
  return 0;
}

UT_TEST(IndependentSmallSliderMovesAreIgnored) {
  Flash::Erase();
  Module* m = NewIndependent();
  m->set_slider(4, 0.53f);  // less than 5 % away
  m->Run(kBlockSize);
  UT_ASSERT_TRUE(!m->ui().slider_led(4));
  UT_ASSERT_TRUE(Sustains(m)[0] < 0.01f);

  m->set_slider(4, 0.6f);
  m->Run(kBlockSize);
  UT_ASSERT_TRUE(m->ui().slider_led(4));
  UT_ASSERT_FLOAT_EQ(Sustains(m)[0], 0.6f, 0.01f);
  delete m;
  return 0;
}

UT_TEST(IndependentTapSelectsAnotherEnvelope) {
  Flash::Erase();
  Module* m = NewIndependent();
  m->set_slider(4, 0.75f);  // envelope 1
  m->Run(kBlockSize);

  m->Tap(2);  // select envelope 3: the sliders are disabled again
  UT_ASSERT_TRUE(!m->ui().slider_led(4));
  UT_ASSERT_EQ(m->ui().led(2), LED_COLOR_YELLOW);  // selected, idle
  UT_ASSERT_EQ(m->ui().led(0), LED_COLOR_OFF);

  m->set_slider(4, 0.25f);
  m->Run(kBlockSize);
  Frame s = Sustains(m);
  UT_ASSERT_FLOAT_EQ(s[0], 0.75f, 0.01f);  // envelope 1 kept its setting
  UT_ASSERT_FLOAT_EQ(s[2], 0.25f, 0.01f);
  UT_ASSERT_TRUE(s[1] < 0.01f);
  delete m;
  return 0;
}

UT_TEST(IndependentTapOnSelectedEnvelopeCopiesThePanel) {
  // Set envelope 1, select envelope 2, tap button 2 again: all sliders and
  // pots are enabled, so envelope 2 becomes a copy of envelope 1.
  Flash::Erase();
  Module* m = NewIndependent();
  m->Tap(0);  // enable all sliders for envelope 1
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    UT_ASSERT_TRUE(m->ui().slider_led(ch));
  }
  SetSliders(m, 0.0f, 0.3f, 0.0f, 0.3f, 0.625f, 0.3f);
  m->Run(kBlockSize);

  m->Tap(1);
  UT_ASSERT_TRUE(!m->ui().slider_led(1));
  m->Tap(1);
  for (size_t ch = 0; ch < kNumChannels; ++ch) {
    UT_ASSERT_TRUE(m->ui().slider_led(ch));
  }
  m->Run(kBlockSize);

  m->Patch(0, GateHigh(m->now(), Seconds(3.0f)));
  Frames f = m->Run(Seconds(5.0f));
  for (const Frame& frame : f) {
    UT_ASSERT_EQ(frame[1], frame[0]);
  }
  UT_ASSERT_TRUE(Max(f, 0) > 0.99f);
  UT_ASSERT_TRUE(Max(f, 2) < 0.01f);
  delete m;
  return 0;
}

UT_TEST(IndependentLongPressTurnsAnEnvelopeIntoAnLfo) {
  Flash::Erase();
  Module* m = NewIndependent();
  m->Tap(3);
  m->Tap(3);  // envelope 4, all sliders on
  SetSliders(m, 0.0f, 0.3f, 0.0f, 0.3f, 0.4f, 0.3f);
  m->Run(kBlockSize);
  m->Tap(0);  // back to envelope 1

  m->LongPress(3);  // no gate patched anywhere
  Frames f = m->Run(Seconds(5.0f));
  UT_ASSERT_TRUE(Peaks(f, 3) >= 3);
  UT_ASSERT_TRUE(Max(f, 2) < 0.01f);
  UT_ASSERT_TRUE(Max(f, 4) < 0.01f);  // not normalled: there is no gate

  // The long press did not change the selection.
  UT_ASSERT_EQ(m->ui().led(0), LED_COLOR_YELLOW);

  m->LongPress(3);  // and back to an envelope: it finishes its cycle
  m->Run(Seconds(3.0f));
  f = m->Run(Seconds(2.0f));
  UT_ASSERT_TRUE(Max(f, 3) < 0.01f);
  delete m;
  return 0;
}

UT_TEST(IndependentStageLeds) {
  Flash::Erase();
  Module* m = NewIndependent();
  m->Tap(0);  // all sliders on for envelope 1
  SetSliders(m, 0.0f, 0.4f, 0.0f, 0.4f, 0.5f, 0.4f);
  m->Run(kBlockSize);

  const size_t start = m->now();
  m->Patch(0, GateHigh(start, Seconds(3.0f)));
  m->Patch(1, Low());
  m->Run(Seconds(0.01f));
  UT_ASSERT_EQ(m->ui().led(0), LED_COLOR_GREEN);   // attack
  m->Run(Seconds(2.5f));
  UT_ASSERT_EQ(m->ui().led(0), LED_COLOR_YELLOW);  // sustain
  m->Run(Seconds(0.5f));
  UT_ASSERT_EQ(m->ui().led(0), LED_COLOR_RED);     // release
  m->Run(Seconds(5.0f));
  UT_ASSERT_EQ(m->ui().led(0), LED_COLOR_YELLOW);  // idle, selected
  UT_ASSERT_EQ(m->ui().led(1), LED_COLOR_OFF);     // idle
  delete m;
  return 0;
}

UT_TEST(IndependentSettingsAreSavedOneSecondAfterTheLastChange) {
  Flash::Erase();
  Module* m = NewIndependent();
  m->Run(Seconds(2.0f));  // let the power-on save happen
  const int writes = Flash::flash()->num_state_writes;

  // Keep moving a slider: nothing is written while it moves...
  m->Tap(0);
  for (int i = 0; i < 10; ++i) {
    m->set_slider(4, i % 2 ? 0.25f : 0.75f);
    m->Run(Seconds(0.3f));
    UT_ASSERT_EQ(Flash::flash()->num_state_writes, writes);
  }
  // ...and it is written once, a second after it stops (the last move was
  // 0.3 s ago).
  m->Run(Seconds(0.6f));
  UT_ASSERT_EQ(Flash::flash()->num_state_writes, writes);
  m->Run(Seconds(0.2f));
  UT_ASSERT_EQ(Flash::flash()->num_state_writes, writes + 1);
  m->Run(Seconds(3.0f));
  UT_ASSERT_EQ(Flash::flash()->num_state_writes, writes + 1);
  delete m;
  return 0;
}

UT_TEST(IndependentSettingsSurviveAPowerCycle) {
  Flash::Erase();
  Frames before;
  {
    Module* m = NewIndependent();
    m->Tap(0);
    // Values that fit the 8-bit storage exactly (n / 256).
    SetSliders(m, 0.0f, 0.5f, 0.0f, 0.25f, 0.625f, 0.25f);
    m->Run(kBlockSize);
    m->Patch(0, GateHigh(m->now(), Seconds(3.0f)));
    m->Patch(1, Low());
    before = m->Run(Seconds(5.0f));
    m->Tap(2);
    m->Tap(2);                 // envelope 3 gets the same...
    m->LongPress(2);           // ...and loops
    m->Run(Seconds(2.0f));     // saved
    delete m;
  }

  // Power on again, with the sliders somewhere else, and don't touch them.
  Module* m = new Module(MULTI_MODE_SIX_INDEPENDENT_EGS);
  for (size_t ch = 0; ch < kNumChannels; ++ch) m->set_slider(ch, 0.1f);
  m->WarmUp();
  m->Patch(0, GateHigh(m->now(), Seconds(3.0f)));
  m->Patch(1, Low());
  Frames f = m->Run(Seconds(5.0f));
  // Envelope 1 plays exactly as before the power cycle.
  for (size_t i = 0; i < f.size(); ++i) {
    UT_ASSERT_EQ(f[i][0], before[i][0]);
  }
  UT_ASSERT_FLOAT_EQ(f[Seconds(2.9f)][0], 0.625f, 0.005f);  // sustain
  UT_ASSERT_TRUE(Max(f, 1) < 0.01f);                         // untouched
  UT_ASSERT_TRUE(Peaks(f, 2) >= 2);                          // still loops
  delete m;
  return 0;
}

int main() {
  UT_RUN_TEST(GatesAreIgnoredWhileWarmingUp);
  UT_RUN_TEST(IdenticalEnvelopesFollowTheSlidersAndOneGate);
  UT_RUN_TEST(PatchedGateBreaksTheNormalisation);
  UT_RUN_TEST(IdenticalButtonsTriggerTheirEnvelopeManually);
  UT_RUN_TEST(IdenticalSliderLedsShowWhichStagesAreOn);
  UT_RUN_TEST(IdenticalModeDoesNotWriteTheFlash);
  UT_RUN_TEST(IndependentSlidersStartDisabledAndOnlySetTheSelectedEnvelope);
  UT_RUN_TEST(IndependentSmallSliderMovesAreIgnored);
  UT_RUN_TEST(IndependentTapSelectsAnotherEnvelope);
  UT_RUN_TEST(IndependentTapOnSelectedEnvelopeCopiesThePanel);
  UT_RUN_TEST(IndependentLongPressTurnsAnEnvelopeIntoAnLfo);
  UT_RUN_TEST(IndependentStageLeds);
  UT_RUN_TEST(IndependentSettingsAreSavedOneSecondAfterTheLastChange);
  UT_RUN_TEST(IndependentSettingsSurviveAPowerCycle);
  return UT_RESULT();
}
