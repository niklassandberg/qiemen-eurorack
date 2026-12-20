// Functional tests of a whole Stages module in the segment generator modes.
//
// These run the real firmware (stages.cc, ui.cc, chain_state.cc,
// cv_reader.cc, settings.cc, segment_generator.cc, ...) on a test panel
// (module.h): the tests only turn the knobs, press the buttons and plug
// cables, and look at the outputs (volts), the LEDs and the flash, checking
// the behaviour described in stages/README.md. Unlike
// test_segment_generator.cc, nothing is configured directly: the segment
// types, loops, ranges, polarity and scales are set with the buttons.

#include <cmath>
#include <set>
#include <vector>

#include "stages/test/functional/module.h"
#include "stages/test/unit/unit_test.h"

using namespace module_test;

namespace {

const float kDefaultLfoHz = 2.0439497f;  // LFO with the slider in the middle

// Waits for the knobs' low-pass filters (CvReader) to settle, so that a
// following button press is not taken for "button + knob".
void Settle(Module* m) { m->Run(0.5f); }

// A fresh, calibrated module in `mode`, fully started.
void Start(Module* m, MultiMode mode, const uint16_t* config = nullptr) {
  FactoryFlash(mode, config);
  m->Boot();
}

bool Near(float a, float b, float tolerance) {
  return fabsf(a - b) <= tolerance;
}

// Turns a single segment into a sequencer step etc. by tapping its button,
// starting from green: 1 tap = yellow, 2 = red, 3 = random (advanced mode).
void TapTimes(Module* m, int ch, int n) {
  for (int i = 0; i < n; ++i) m->Tap(ch);
}

}  // namespace

// Power on: the LEDs show the mode (button 1 red = segment generator) while
// the module looks for neighbours for 2 s, then the segment types. During the
// next 2 s every gate input still counts as patched, so an unpatched yellow
// step acts as a sample & hold that never samples (0 V); after that it
// follows its slider.
UT_TEST(PowerOnShowsModeThenStartsUnpatchedSegments) {
  const uint16_t config[kNumChannels] = { 0, 1, 0, 0, 0, 0 };  // 2nd yellow
  FactoryFlash(MULTI_MODE_STAGES, config);
  Module m;
  m.Slider(1, 0.5f);
  m.PowerOn();

  Recording discovery = m.Run(2.0f);
  UT_ASSERT_TRUE(discovery.LedFraction(kTypeLed[0], LED_COLOR_RED) > 0.9f);
  // The other mode LEDs stay dark apart from the yellow discovery chase.
  UT_ASSERT_TRUE(discovery.LedFraction(kTypeLed[3], LED_COLOR_RED) == 0.0f);
  UT_ASSERT_TRUE(discovery.LedFraction(kTypeLed[3], LED_COLOR_YELLOW) > 0.0f);

  Recording starting = m.Run(1.8f);
  UT_ASSERT_TRUE(starting.Slice(0.5f, 1.8f).LedFraction(
      kTypeLed[0], LED_COLOR_GREEN) > 0.9f);
  UT_ASSERT_TRUE(starting.Slice(0.5f, 1.8f).LedFraction(
      kTypeLed[1], LED_COLOR_YELLOW) > 0.9f);
  UT_ASSERT_TRUE(starting.Max(1) < 0.01f);

  Recording ready = m.Run(0.5f);
  UT_ASSERT_FLOAT_EQ(ready.last(1), 4.0f, 0.01f);
  for (int ch : { 0, 2, 3, 4, 5 }) {
    UT_ASSERT_TRUE(fabsf(ready.Max(ch)) < 0.01f);  // single green: 0 V
  }
  return 0;
}

// Segment generator mode: a short press cycles green -> yellow -> red ->
// green. Unpatched, yellow (slew) and red (delay) output the slider level and
// green outputs nothing.
UT_TEST(TapCyclesGreenYellowRed) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(2, 0.5f);
  Settle(&m);

  const uint32_t colors[] = {
      LED_COLOR_YELLOW, LED_COLOR_RED, LED_COLOR_GREEN, LED_COLOR_YELLOW };
  const float volts[] = { 4.0f, 4.0f, 0.0f, 4.0f };
  for (int i = 0; i < 4; ++i) {
    m.Tap(2);
    Recording r = m.Run(0.5f);
    UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], colors[i]) > 0.7f);
    UT_ASSERT_FLOAT_EQ(r.last(2), volts[i], 0.01f);
    // The neighbours are untouched.
    UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_GREEN) > 0.7f);
    UT_ASSERT_TRUE(r.LedFraction(kTypeLed[3], LED_COLOR_GREEN) > 0.7f);
  }
  return 0;
}

// Advanced mode has a fourth segment type after red: random, shown by an LED
// morphing between red and green. Unpatched and not looping it is the
// double-scroll attractor, which keeps moving. The next tap goes back to
// green, which in advanced mode is a rise & fall slew of the CV input.
UT_TEST(AdvancedModeAddsRandomSegmentType) {
  Module m;
  Start(&m, MULTI_MODE_STAGES_ADVANCED);
  m.Slider(2, 0.5f);
  m.Pot(2, 0.5f);
  Settle(&m);

  TapTimes(&m, 2, 3);
  Recording r = m.Run(4.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_RED) > 0.1f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_GREEN) > 0.1f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_YELLOW) == 0.0f);
  UT_ASSERT_TRUE(r.Max(2) - r.Min(2) > 1.0f);

  m.Tap(2);
  m.Cv(2, 3.0f);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.Slice(0.2f, 1.0f).LedFraction(
      kTypeLed[2], LED_COLOR_GREEN) > 0.9f);
  UT_ASSERT_FLOAT_EQ(r.last(2), 3.0f, 0.05f);
  return 0;
}

// Holding a button for about a second toggles the loop: a single green
// segment becomes a free-running LFO at the slider's frequency (0-8 V), and
// its LED pulses. The segment type does not change. Another long press stops
// it.
UT_TEST(LongPressTurnsGreenIntoLfoAndBack) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  Settle(&m);

  m.LongPress(0);
  Recording r = m.Run(5.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kDefaultLfoHz, 0.03f);
  UT_ASSERT_FLOAT_EQ(r.Min(0), 0.0f, 0.05f);
  UT_ASSERT_FLOAT_EQ(r.Max(0), 8.0f, 0.05f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_YELLOW) == 0.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) == 0.0f);
  // Default range: the LED pulses about twice a second.
  UT_ASSERT_FLOAT_EQ(r.LedPulseRate(kTypeLed[0]), 1000.0f / 512.0f, 0.1f);

  m.LongPress(0);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(fabsf(r.Slice(0.1f, 1.0f).Max(0)) < 0.01f);
  UT_ASSERT_TRUE(r.Slice(0.2f, 1.0f).LedFraction(
      kTypeLed[0], LED_COLOR_GREEN) > 0.9f);
  return 0;
}

// Holding a button for 5 s selects the mode of that button (here button 4:
// six identical envelopes). The LEDs show the new mode while the module
// restarts, the mode is saved, it survives a power cycle, and the long hold
// did not toggle the loop of that segment. Holding button 1 goes back.
UT_TEST(HoldingFiveSecondsSwitchesMode) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  // A typical envelope on the sliders (delay, attack, hold, decay, sustain,
  // release), all to be played by the gate on channel 1.
  const float sliders[] = { 0.0f, 0.2f, 0.0f, 0.2f, 0.6f, 0.2f };
  for (int ch = 0; ch < kChannels; ++ch) m.Slider(ch, sliders[ch]);
  Settle(&m);

  m.Press(3);
  m.Run(5.1f);
  Recording switching = m.Run(0.3f);
  UT_ASSERT_TRUE(switching.LedFraction(kTypeLed[3], LED_COLOR_RED) > 0.9f);
  UT_ASSERT_TRUE(switching.LedFraction(kTypeLed[0], LED_COLOR_RED) == 0.0f);
  m.Release(3);
  m.Run(1.5f);
  UT_ASSERT_EQ(FlashState().multimode, MULTI_MODE_SIX_IDENTICAL_EGS);
  UT_ASSERT_EQ(FlashState().segment_configuration[3], 0);

  m.Patch(0, m.GateAt(0.2f, 1.0f));
  Recording r = m.Run(1.5f);
  for (int ch = 0; ch < kChannels; ++ch) {
    UT_ASSERT_FLOAT_EQ(r.Slice(1.0f, 1.2f).Mean(ch), 0.6f * 8.0f, 0.1f);
    UT_ASSERT_TRUE(r.last(ch) < 0.1f);
  }

  // Power cycle: still six envelopes.
  m.Unpatch(0);
  m.PowerOn();
  m.Run(1.0f);
  m.Patch(0, m.GateAt(0.2f, 1.0f));
  r = m.Run(1.5f);
  UT_ASSERT_FLOAT_EQ(r.Slice(1.0f, 1.2f).Mean(5), 0.6f * 8.0f, 0.1f);

  // Back to the segment generator; channel 4 is not looping.
  m.Unpatch(0);
  m.Press(0);
  m.Run(5.2f);
  m.Release(0);
  m.Run(4.5f);
  UT_ASSERT_EQ(FlashState().multimode, MULTI_MODE_STAGES);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[3], LED_COLOR_GREEN) > 0.95f);
  UT_ASSERT_EQ(FlashState().segment_configuration[3], 0);
  return 0;
}

// Settings are written to flash 1 s after the last change, once for a burst
// of changes, and all LEDs blink off for 120 ms when it happens.
UT_TEST(SavesOneSecondAfterLastChangeWithBlink) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  Settle(&m);
  const int writes = FlashWrites();

  m.Tap(1);
  m.Run(0.3f);
  m.Tap(2);
  m.Run(0.3f);
  m.Tap(3);  // the last change, 0.05 s ago
  Recording before = m.Run(0.85f);
  UT_ASSERT_EQ(FlashWrites(), writes);
  for (int ch = 0; ch < kChannels; ++ch) {
    UT_ASSERT_TRUE(before.LedOn(kTypeLed[ch]) > 0.8f);
  }

  Recording save = m.Run(0.3f);
  UT_ASSERT_EQ(FlashWrites(), writes + 1);
  for (int ch : { 1, 2, 3 }) {
    UT_ASSERT_EQ(FlashState().segment_configuration[ch], segment::TYPE_STEP);
  }
  // Find the blink: every LED off for 120 ms.
  int longest_dark = 0;
  int dark = 0;
  for (const LedFrame& l : save.leds) {
    bool all_off = true;
    for (int led = 0; led < kNumLeds; ++led) all_off &= l[led] == 0;
    dark = all_off ? dark + 1 : 0;
    longest_dark = std::max(longest_dark, dark);
  }
  UT_ASSERT_TRUE(longest_dark >= 115 && longest_dark <= 125);

  m.Run(2.0f);
  UT_ASSERT_EQ(FlashWrites(), writes + 1);
  return 0;
}

// What the user set up with the buttons comes back after a power cycle.
UT_TEST(SetupSurvivesPowerCycle) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  m.Slider(1, 0.75f);
  m.Slider(2, 0.25f);
  Settle(&m);
  m.LongPress(0);          // green LFO
  m.Tap(1);                // yellow...
  m.HoldAndWigglePot(1);   // ...bipolar
  TapTimes(&m, 2, 2);      // red
  m.Run(1.5f);

  m.PowerOn();
  m.Run(4.3f);
  Recording r = m.Run(5.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kDefaultLfoHz, 0.03f);
  // Bipolar step: the slider goes from -8 V to +8 V, so 3/4 is +4 V.
  UT_ASSERT_FLOAT_EQ(r.last(1), 4.0f, 0.02f);
  UT_ASSERT_FLOAT_EQ(r.last(2), 2.0f, 0.02f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_RED) > 0.9f);
  return 0;
}

// Button + pot wiggle toggles the polarity of an LFO: 0..8 V becomes -5..+5 V
// and the LED blinks dim red about once a second. Although the button was
// held for longer than a long press, the loop and the type did not change.
UT_TEST(ButtonAndPotTogglePolarity) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  Settle(&m);
  m.LongPress(0);
  Recording r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) == 0.0f);

  m.HoldAndWigglePot(0);  // holds the button for 0.65 s
  r = m.Run(4.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kDefaultLfoHz, 0.03f);
  UT_ASSERT_FLOAT_EQ(r.Min(0), -5.0f, 0.05f);
  UT_ASSERT_FLOAT_EQ(r.Max(0), 5.0f, 0.05f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_YELLOW) == 0.0f);
  // Dim red during the first 256 ms of every 1024 ms, and only then.
  int red = 0;
  int red_outside_window = 0;
  int red_windows = 0;
  bool in_red = false;
  for (size_t i = 0; i < r.leds.size(); ++i) {
    uint32_t ms = stmlib::system_clock.milliseconds() - r.leds.size() + i + 1;
    bool window = ((ms >> 8) & 3) == 0;
    bool is_red = r.leds[i][kTypeLed[0]] == LED_COLOR_RED;
    red += is_red;
    red_outside_window += is_red && !window;
    if (is_red && !in_red) ++red_windows;
    in_red = window && (in_red || is_red);
  }
  UT_ASSERT_TRUE(red > 0);
  UT_ASSERT_EQ(red_outside_window, 0);
  UT_ASSERT_TRUE(red_windows >= 3 && red_windows <= 5);

  m.HoldAndWigglePot(0);
  r = m.Run(2.0f);
  UT_ASSERT_FLOAT_EQ(r.Min(0), 0.0f, 0.05f);
  UT_ASSERT_FLOAT_EQ(r.Max(0), 8.0f, 0.05f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) == 0.0f);
  return 0;
}

// While a button is held, its slider is locked: moving it does not change
// the output. After the release, the value glides to the new slider position
// (within 2 s), and the slider LED is dimmed while it does.
UT_TEST(HeldButtonLocksSliderThenGlides) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  // The slider stays in its bottom quarter, so that moving it with the
  // button held keeps the step unquantized (it would select a scale above).
  m.Slider(1, 0.24f);
  Settle(&m);
  m.Tap(1);  // yellow: follows the slider
  Recording r = m.Run(0.5f);
  UT_ASSERT_FLOAT_EQ(r.last(1), 1.92f, 0.01f);

  m.Press(1);
  m.Run(0.1f);
  m.Slider(1, 0.02f);
  r = m.Run(0.5f);
  UT_ASSERT_FLOAT_EQ(r.Min(1), 1.92f, 0.01f);

  m.Release(1);
  r = m.Run(2.0f);
  const float after_200ms = r.Slice(0.2f, 0.21f).Mean(1);
  UT_ASSERT_TRUE(after_200ms < 1.8f && after_200ms > 0.3f);
  UT_ASSERT_FLOAT_EQ(r.last(1), 0.16f, 0.01f);
  UT_ASSERT_TRUE(r.Slice(0.0f, 0.15f).LedOn(kSliderLed[1]) < 0.95f);
  UT_ASSERT_TRUE(r.Slice(1.5f, 2.0f).LedOn(kSliderLed[1]) > 0.99f);
  // Nothing else changed: still an unquantized yellow step.
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_YELLOW) > 0.9f);
  return 0;
}

// Button + slider sets the frequency range of an LFO: bottom = slow (1/16),
// middle = default, near the top = fast (x64), very top = the audio-rate
// oscillator (x128, middle C with the slider in the middle). The speed of the
// LED's pulsing shows the range, and the audio range flips the LED between
// green and red.
UT_TEST(ButtonAndSliderSetLfoRange) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  Settle(&m);
  m.LongPress(0);

  m.HoldAndMoveSlider(0, 0.0f);
  m.Run(1.0f);  // the slider glides back to the middle
  Recording slow = m.Run(24.0f);
  UT_ASSERT_FLOAT_EQ(slow.Frequency(0), kDefaultLfoHz / 16.0f, 0.004f);
  UT_ASSERT_FLOAT_EQ(slow.LedPulseRate(kTypeLed[0]), 1000.0f / 2048.0f, 0.03f);

  m.HoldAndMoveSlider(0, 0.9f);
  m.Run(1.0f);
  Recording fast = m.Run(2.0f);
  UT_ASSERT_FLOAT_EQ(fast.Frequency(0), kDefaultLfoHz * 64.0f, 1.0f);
  UT_ASSERT_FLOAT_EQ(fast.LedPulseRate(kTypeLed[0]), 1000.0f / 128.0f, 0.5f);

  m.HoldAndMoveSlider(0, 1.0f);
  m.Run(1.0f);
  Recording audio = m.Run(2.0f);
  UT_ASSERT_FLOAT_EQ(audio.Frequency(0), 261.6255f, 1.0f);
  UT_ASSERT_TRUE(audio.LedFraction(kTypeLed[0], LED_COLOR_RED) > 0.05f);
  UT_ASSERT_TRUE(audio.LedFraction(kTypeLed[0], LED_COLOR_GREEN) > 0.2f);

  m.HoldAndMoveSlider(0, 0.6f);
  m.Run(1.0f);
  Recording normal = m.Run(4.0f);
  UT_ASSERT_FLOAT_EQ(normal.Frequency(0), kDefaultLfoHz, 0.03f);
  UT_ASSERT_TRUE(normal.LedFraction(kTypeLed[0], LED_COLOR_RED) == 0.0f);
  return 0;
}

// Button + slider on a gated green segment (a decay envelope) sets its time
// range: bottom = fast, middle = default, top = slow. A non-default range is
// shown by the LED ramping down instead of staying solid.
UT_TEST(ButtonAndSliderSetEnvelopeTimeRange) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  m.Patch(1, m.Low());  // a dummy cable: the green stays a single segment
  m.Patch(0, m.Low());
  Settle(&m);

  auto decay_seconds = [&m]() {
    m.Patch(0, m.GateAt(0.01f, 0.005f));
    Recording r = m.Run(30.0f);
    for (size_t i = Samples(0.02f); i < r.size(); ++i) {
      if (r.at(i, 0) < 0.4f) return (i - Samples(0.01f)) / kSampleRateHz;
    }
    return 1000.0f;
  };

  const float normal = decay_seconds();
  Recording r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[0]) > 0.99f);

  m.HoldAndMoveSlider(0, 0.0f);
  m.Run(1.0f);
  const float fast = decay_seconds();
  r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[0]) < 0.9f);

  m.HoldAndMoveSlider(0, 1.0f);
  m.Run(1.0f);
  const float slow = decay_seconds();
  r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[0]) < 0.9f);

  UT_ASSERT_TRUE(normal > 0.05f && normal < 5.0f);
  UT_ASSERT_TRUE(fast < normal / 4.0f);
  UT_ASSERT_TRUE(slow > normal * 4.0f);
  return 0;
}

// Collects the output levels of `ch` while its slider sweeps from 0 to 1 in
// `seconds`; only levels that have been steady for 1 ms (not in the middle
// of the step's short slew to a new note).
std::vector<float> SweepLevels(Module* m, int ch, float seconds) {
  std::vector<float> levels;
  const int steps = 200;
  for (int i = 0; i <= steps; ++i) {
    m->Slider(ch, static_cast<float>(i) / steps);
    Recording r = m->Run(seconds / steps);
    const Recording end = r.Slice(seconds / steps - 0.001f, seconds / steps);
    if (end.Max(ch) - end.Min(ch) < 0.001f) {
      levels.push_back(r.last(ch));
    }
  }
  return levels;
}

// Button + slider on a yellow segment picks a quantizer scale (bottom to top:
// off, chromatic, major, pentatonic). The LED flashes in the scale's color
// while the button is held. Quantized, the slider covers 0-2 V and only
// notes of the scale come out.
UT_TEST(ButtonAndSliderQuantizeStep) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(1, 0.0f);
  Settle(&m);
  m.Tap(1);

  // Major scale (the third quarter of the slider): yellow flashes.
  m.Press(1);
  m.Run(0.05f);
  m.Slider(1, 0.6f);
  Recording held = m.Run(0.5f);
  m.Release(1);
  m.Run(1.0f);
  UT_ASSERT_TRUE(held.Slice(0.2f, 0.5f).LedFraction(
      kTypeLed[1], LED_COLOR_YELLOW) > 0.3f);
  UT_ASSERT_TRUE(held.Slice(0.2f, 0.5f).LedFraction(
      kTypeLed[1], LED_COLOR_OFF) > 0.3f);

  std::vector<float> levels = SweepLevels(&m, 1, 4.0f);
  std::set<int> notes;
  std::set<int> pitch_classes;
  const std::set<int> major = { 0, 2, 4, 5, 7, 9, 11 };
  for (float v : levels) {
    const float semitones = v * 12.0f;
    const int note = static_cast<int>(lroundf(semitones));
    UT_ASSERT_FLOAT_EQ(semitones, static_cast<float>(note), 0.02f);
    notes.insert(note);
    pitch_classes.insert(note % 12);
  }
  for (int pc : pitch_classes) UT_ASSERT_TRUE(major.count(pc));
  UT_ASSERT_EQ(pitch_classes.size(), 7u);
  UT_ASSERT_TRUE(*notes.begin() == 0 && *notes.rbegin() == 24);

  // Chromatic (second quarter): every semitone from 0 to 2 V.
  m.Slider(1, 0.0f);
  Settle(&m);
  m.HoldAndSetSlider(1, 0.3f);
  m.Run(1.0f);
  levels = SweepLevels(&m, 1, 4.0f);
  notes.clear();
  for (float v : levels) {
    const float semitones = v * 12.0f;
    UT_ASSERT_FLOAT_EQ(semitones, roundf(semitones), 0.02f);
    notes.insert(static_cast<int>(lroundf(semitones)));
  }
  UT_ASSERT_EQ(notes.size(), 25u);

  // Off (bottom quarter): continuous again.
  m.Slider(1, 0.0f);
  Settle(&m);
  m.HoldAndSetSlider(1, 0.1f);
  m.Slider(1, 0.52f);
  Recording r = m.Run(2.0f);
  UT_ASSERT_FLOAT_EQ(r.last(1), 0.52f * 8.0f, 0.01f);
  return 0;
}

// A bipolar step's slider goes from -8 V to +8 V.
UT_TEST(BipolarStepCoversPlusMinusEightVolts) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(1, 0.5f);
  Settle(&m);
  m.Tap(1);
  m.HoldAndWigglePot(1);
  m.Run(1.0f);
  const float positions[] = { 0.0f, 0.25f, 0.5f, 1.0f };
  const float volts[] = { -8.0f, -4.0f, 0.0f, 8.0f };
  for (int i = 0; i < 4; ++i) {
    m.Slider(1, positions[i]);
    Recording r = m.Run(0.5f);
    UT_ASSERT_FLOAT_EQ(r.last(1), volts[i], 0.01f);
  }
  return 0;
}

// Plugging a clock into a looping green segment makes it a clocked LFO (here
// x1: it follows the clock). Holding the button while plugging the cable in
// makes it a resettable LFO instead: it keeps its own frequency and restarts
// its cycle on every trigger. Unplugging (once the module has been on for 5 s)
// forgets this.
UT_TEST(HoldingButtonWhilePatchingMakesResettableLfo) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  Settle(&m);
  m.LongPress(0);
  m.Patch(1, m.Low());  // a dummy cable: the green stays a single segment

  // Plain patch: clocked at 0.5 Hz.
  m.Patch(0, m.Clock(0.5f));
  m.Run(6.0f);
  Recording clocked = m.Run(8.0f);
  UT_ASSERT_FLOAT_EQ(clocked.Frequency(0), 0.5f, 0.02f);

  m.Unpatch(0);
  m.Run(3.0f);

  // Patched while holding the button.
  m.Press(0);
  m.Run(0.1f);
  const uint32_t start = m.now();
  m.Patch(0, m.Clock(0.5f));
  m.Run(0.3f);
  m.Release(0);
  Recording r = m.Run(8.0f);
  const size_t offset = m.now() - Samples(8.0f) - start;  // first sample's t
  // Between two triggers (2 s) it runs at its own 2.04 Hz: 4 cycles.
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kDefaultLfoHz, 0.1f);
  // Each trigger restarts the cycle: the same level 5 ms after each one.
  std::vector<float> after_trigger;
  const size_t period = Samples(2.0f);
  for (size_t t = period - offset % period; t + Samples(0.006f) < r.size();
       t += period) {
    after_trigger.push_back(r.at(t + Samples(0.005f), 0));
  }
  UT_ASSERT_TRUE(after_trigger.size() >= 3);
  for (float v : after_trigger) {
    UT_ASSERT_FLOAT_EQ(v, after_trigger[0], 0.02f);
  }
  UT_ASSERT_TRUE(after_trigger[0] < 0.5f);  // the start of the cycle

  // Unplug and plug again without the button: clocked again.
  m.Unpatch(0);
  m.Run(3.0f);
  m.Patch(0, m.Clock(0.5f));
  m.Run(6.0f);
  clocked = m.Run(8.0f);
  UT_ASSERT_FLOAT_EQ(clocked.Frequency(0), 0.5f, 0.02f);
  return 0;
}

// A clocked red or green segment followed by two or more yellow steps is a
// sequencer: each clock moves to the next step, the output is the step's
// level, and the output of each step is a gate (8 V) while that step plays.
// A dummy cable on the 5th channel ends the group.
void StartSequencer(Module* m, segment::Type head = segment::TYPE_HOLD,
                    float s1 = 0.25f, float s2 = 0.5f, float s3 = 0.125f) {
  Start(m, MULTI_MODE_STAGES);
  m->Slider(0, 0.0f);  // above 1/8, the slider resets to the first step
  m->Pot(0, 0.0f);     // direction: up
  m->Slider(1, s1);
  m->Slider(2, s2);
  m->Slider(3, s3);
  Settle(m);
  TapTimes(m, 0, head == segment::TYPE_HOLD ? 2 : 0);
  for (int ch : { 1, 2, 3 }) m->Tap(ch);
  m->Patch(4, Module::Low());
  m->Patch(0, Module::Low());
  m->Run(0.5f);
}

// The output level of each of `n` clock periods, sampled 3/4 of the way
// through (the clock starts at the beginning of the first period).
std::vector<float> StepLevels(Module* m, int ch, int n, float period,
                              std::vector<Frame>* frames = nullptr) {
  std::vector<float> levels;
  for (int i = 0; i < n; ++i) {
    Recording r = m->Run(period);
    levels.push_back(r.at(r.size() * 3 / 4, ch));
    if (frames) frames->push_back(r.volts[r.size() * 3 / 4]);
  }
  return levels;
}

UT_TEST(RedAndYellowsMakeASequencer) {
  Module m;
  StartSequencer(&m);
  m.Patch(0, m.GateAt(0.1f, 0.01f));  // first clock: 2nd step
  m.Run(0.2f);
  m.Patch(0, m.Clock(4.0f));  // 3rd step, then 1st, 2nd, ...
  std::vector<Frame> frames;
  std::vector<float> levels = StepLevels(&m, 0, 6, 0.25f, &frames);
  const float expected[] = { 1.0f, 2.0f, 4.0f, 1.0f, 2.0f, 4.0f };
  for (int i = 0; i < 6; ++i) {
    UT_ASSERT_FLOAT_EQ(levels[i], expected[i], 0.01f);
    // Gate outputs: 8 V on the playing step only.
    const int step = i % 3 == 0 ? 3 : i % 3;
    for (int ch = 1; ch <= 3; ++ch) {
      UT_ASSERT_FLOAT_EQ(frames[i][ch], ch == step ? 8.0f : 0.0f, 0.01f);
    }
  }
  return 0;
}

// With a green first segment the sequencer is quantized (extended sequencer
// firmware): each step's slider covers one octave of semitones, bottom to
// top, and a bipolar step reaches down one octave (README: "negative
// quantized values in extended sequencer").
UT_TEST(GreenHeadedSequencerPlaysSemitones) {
  Module m;
  StartSequencer(&m, segment::TYPE_RAMP, 0.0f, 0.5f, 1.0f);
  m.Patch(0, m.Clock(4.0f));  // 2nd step, 3rd, 1st, ...
  std::vector<float> levels = StepLevels(&m, 0, 3, 0.25f);
  UT_ASSERT_FLOAT_EQ(levels[0], 6.0f / 12.0f, 0.005f);
  UT_ASSERT_FLOAT_EQ(levels[1], 12.0f / 12.0f, 0.005f);
  UT_ASSERT_FLOAT_EQ(levels[2], 0.0f, 0.005f);

  // A slider between two notes plays the nearest one.
  m.Slider(1, 0.3f);  // 3.6 semitones up
  levels = StepLevels(&m, 0, 3, 0.25f);
  UT_ASSERT_FLOAT_EQ(levels[2], 4.0f / 12.0f, 0.005f);

  // Bipolar 3rd step at the bottom: one octave down.
  m.Patch(0, Module::Low());
  m.HoldAndWigglePot(3);
  m.Slider(3, 0.0f);
  m.Run(0.5f);
  m.Patch(0, m.Clock(4.0f));
  levels = StepLevels(&m, 0, 3, 0.25f);
  bool octave_down = false;
  for (float v : levels) octave_down |= Near(v, -1.0f, 0.005f);
  UT_ASSERT_TRUE(octave_down);
  return 0;
}

// Pressing two buttons of a group together makes a loop from the first to
// the second; in a sequencer, only the steps of the loop play. The loop's
// first and last LEDs pulse.
UT_TEST(TwoButtonsSetSequencerLoop) {
  Module m;
  StartSequencer(&m);
  m.Press(2);
  m.Press(3);
  m.Run(0.2f);
  m.Release(2);
  m.Release(3);
  m.Run(1.5f);  // past the save blink
  Recording r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[2]) < 0.8f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[3]) < 0.8f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[1]) > 0.95f);
  // Still yellow steps: the two presses did not change the types.
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_GREEN) == 0.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[3], LED_COLOR_GREEN) == 0.0f);

  m.Patch(0, m.Clock(4.0f));
  std::vector<float> levels = StepLevels(&m, 0, 6, 0.25f);
  for (int i = 0; i < 6; ++i) {
    UT_ASSERT_TRUE(Near(levels[i], 4.0f, 0.01f) ||
                   Near(levels[i], 1.0f, 0.01f));
    if (i > 0) UT_ASSERT_TRUE(!Near(levels[i], levels[i - 1], 0.01f));
  }
  return 0;
}

// Unplugging the clock of a group does not break the group at once: for 2 s
// the other segments stay part of it (here a step keeps outputting its gate
// level), then they go back to being single segments (the step follows its
// slider).
UT_TEST(UnpluggingKeepsGroupForTwoSeconds) {
  Module m;
  StartSequencer(&m);
  m.Patch(0, m.Clock(4.0f));
  m.Run(1.0f);
  m.Unpatch(0);
  Recording r = m.Run(3.0f);
  Recording early = r.Slice(0.0f, 1.8f);
  for (size_t i = 0; i < early.size(); ++i) {
    const float v = early.at(i, 1);
    UT_ASSERT_TRUE(Near(v, 0.0f, 0.01f) || Near(v, 8.0f, 0.01f));
  }
  UT_ASSERT_FLOAT_EQ(r.last(1), 2.0f, 0.01f);
  return 0;
}

// Ramps track the level of the segments around them (README: "start and end
// value tracking"). In an attack - sustain - release group, the sustain
// (looping red) follows its CV input in real time, so the envelope works as a
// VCA on that CV, and the release starts from wherever the sustain is.
UT_TEST(RampsTrackNeighbourLevels) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.2f);   // attack
  m.Slider(1, 0.0f);   // sustain level: from the CV
  m.Slider(2, 0.3f);   // release
  Settle(&m);
  TapTimes(&m, 1, 2);
  m.LongPress(1);
  m.Patch(3, Module::Low());  // ends the group
  m.Patch(0, Module::Low());
  m.Run(0.5f);

  m.Cv(1, 3.0f);
  m.Patch(0, m.GateAt(0.0f, 2.0f));
  Recording r = m.Run(0.6f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 3.0f, 0.02f);
  m.Cv(1, 5.0f);
  r = m.Run(0.6f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 5.0f, 0.02f);
  m.Cv(1, 1.5f);
  r = m.Run(0.6f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 1.5f, 0.02f);

  // Release: from 1.5 V down to 0, without a jump.
  r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.last(0) < 0.01f);
  float max_step = 0.0f;
  for (size_t i = 1; i < r.size(); ++i) {
    max_step = std::max(max_step, fabsf(r.at(i, 0) - r.at(i - 1, 0)));
  }
  UT_ASSERT_TRUE(max_step < 0.05f);
  return 0;
}

// Holding the first button while powering on toggles the color-blind mode,
// which is saved. In it, a red segment's LED is dimmed instead of solid.
UT_TEST(ButtonOneAtPowerOnTogglesColorBlindMode) {
  const uint16_t config[kNumChannels] = { 0, 0, 2, 0, 0, 0 };  // 3rd red
  FactoryFlash(MULTI_MODE_STAGES, config);
  Module m;
  m.Boot();
  Recording r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_RED) > 0.95f);

  m.Press(0);
  m.PowerOn();
  m.Run(0.3f);
  m.Release(0);
  m.Run(5.0f);
  UT_ASSERT_EQ(FlashState().color_blind, 1);
  r = m.Run(1.0f);
  const float dimmed = r.LedFraction(kTypeLed[2], LED_COLOR_RED);
  UT_ASSERT_TRUE(dimmed > 0.05f && dimmed < 0.2f);

  m.Press(0);
  m.PowerOn();
  m.Run(0.3f);
  m.Release(0);
  m.Run(5.0f);
  UT_ASSERT_EQ(FlashState().color_blind, 0);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[2], LED_COLOR_RED) > 0.95f);
  return 0;
}

// The slow LFO mode (only reachable from settings saved by older firmware)
// works like the segment generator with LFOs 8 times slower.
UT_TEST(SlowLfoModeDividesLfoFrequencyByEight) {
  Module m;
  Start(&m, MULTI_MODE_STAGES_SLOW_LFO);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  Settle(&m);
  m.LongPress(0);
  Recording r = m.Run(12.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kDefaultLfoHz / 8.0f, 0.005f);
  return 0;
}

// ---------------------------------------------------------------------------
// Sequencer directions and reset (the first segment's pot and slider).

// The first segment's pot picks the direction, in 7 zones.
float DirectionPot(int direction) { return (direction + 0.5f) / 7.0f; }

enum {
  UP, DOWN, UP_DOWN, ALTERNATING, RANDOM, RANDOM_WITHOUT_REPEAT, ADDRESSABLE
};

// A 3-step sequencer (1 V, 2 V, 4 V) playing in `direction`; returns the
// levels of `n` clocks.
std::vector<float> PlayDirection(Module* m, int direction, int n) {
  m->Pot(0, DirectionPot(direction));
  Settle(m);
  m->Patch(0, m->Clock(4.0f));
  std::vector<float> levels = StepLevels(m, 0, n, 0.25f);
  m->Patch(0, Module::Low());
  m->Run(0.2f);
  return levels;
}

// Do the levels follow `cycle`, starting anywhere in it?
bool FollowsCycle(const std::vector<float>& levels,
                  const std::vector<float>& cycle) {
  for (size_t offset = 0; offset < cycle.size(); ++offset) {
    bool match = true;
    for (size_t i = 0; i < levels.size(); ++i) {
      match &= Near(levels[i], cycle[(i + offset) % cycle.size()], 0.01f);
    }
    if (match) return true;
  }
  return false;
}

// The first pot picks how the sequencer moves on each clock: up, down,
// up-down (pendulum), alternating with the first step (pedal), random, and
// random without repeating a step.
UT_TEST(SequencerDirections) {
  Module m;
  StartSequencer(&m, segment::TYPE_HOLD, 0.125f, 0.25f, 0.5f);

  UT_ASSERT_TRUE(FollowsCycle(PlayDirection(&m, UP, 9), { 1, 2, 4 }));
  UT_ASSERT_TRUE(FollowsCycle(PlayDirection(&m, DOWN, 9), { 4, 2, 1 }));
  UT_ASSERT_TRUE(FollowsCycle(PlayDirection(&m, UP_DOWN, 12), { 1, 2, 4, 2 }));
  UT_ASSERT_TRUE(
      FollowsCycle(PlayDirection(&m, ALTERNATING, 12), { 2, 1, 4, 1 }));

  for (int direction : { RANDOM, RANDOM_WITHOUT_REPEAT }) {
    std::vector<float> levels = PlayDirection(&m, direction, 40);
    std::set<int> heard;
    int repeats = 0;
    for (size_t i = 0; i < levels.size(); ++i) {
      UT_ASSERT_TRUE(Near(levels[i], 1.0f, 0.01f) ||
                     Near(levels[i], 2.0f, 0.01f) ||
                     Near(levels[i], 4.0f, 0.01f));
      heard.insert(static_cast<int>(roundf(levels[i])));
      if (i > 0) repeats += Near(levels[i], levels[i - 1], 0.01f);
    }
    UT_ASSERT_EQ(heard.size(), 3u);
    if (direction == RANDOM) {
      UT_ASSERT_TRUE(repeats > 0);
    } else {
      UT_ASSERT_EQ(repeats, 0);
    }
  }
  return 0;
}

// Addressable direction (last zone of the pot): the first slider picks the
// step. Without clock the step follows the slider; with a clock, the slider
// is only read on each clock.
UT_TEST(AddressableSequencer) {
  Module m;
  StartSequencer(&m, segment::TYPE_HOLD, 0.125f, 0.25f, 0.5f);
  m.Pot(0, DirectionPot(ADDRESSABLE));
  Settle(&m);
  const float address[] = { 1.0f / 6.0f, 0.5f, 5.0f / 6.0f };
  const float volts[] = { 1.0f, 2.0f, 4.0f };
  for (int i : { 0, 2, 1, 0 }) {
    m.Slider(0, address[i]);
    Recording r = m.Run(0.3f);
    UT_ASSERT_FLOAT_EQ(r.last(0), volts[i], 0.01f);
  }

  m.Slider(0, address[2]);
  m.Run(0.3f);
  m.Patch(0, m.Clock(4.0f));  // a clock now, then every 0.25 s
  m.Run(0.1f);
  m.Slider(0, address[0]);
  Recording r = m.Run(0.1f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 4.0f, 0.01f);  // held until the next clock
  m.Run(0.1f);
  r = m.Run(0.1f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 1.0f, 0.01f);
  return 0;
}

// Raising the first slider (above 1/8) sends the sequencer back to the first
// step and holds it there, ignoring the clock, until the slider goes back
// down.
UT_TEST(FirstSliderResetsSequencer) {
  Module m;
  StartSequencer(&m, segment::TYPE_HOLD, 0.125f, 0.25f, 0.5f);
  m.Patch(0, m.Clock(4.0f));
  StepLevels(&m, 0, 2, 0.25f);  // somewhere after the first step

  m.Slider(0, 0.5f);
  std::vector<float> held = StepLevels(&m, 0, 4, 0.25f);
  for (float v : held) UT_ASSERT_FLOAT_EQ(v, 1.0f, 0.01f);

  m.Slider(0, 0.0f);
  StepLevels(&m, 0, 1, 0.25f);
  UT_ASSERT_TRUE(FollowsCycle(StepLevels(&m, 0, 6, 0.25f), { 1, 2, 4 }));
  return 0;
}

// ---------------------------------------------------------------------------
// Properties set with button + pot, through the panel.

// Two short triggers, at `first` and `second` seconds from now.
GateFn TwoTriggers(const Module& m, float first, float second) {
  const uint32_t a = m.now() + Samples(first);
  const uint32_t b = m.now() + Samples(second);
  const uint32_t w = Samples(0.002f);
  return [=](uint32_t t) {
    return (t >= a && t < a + w) || (t >= b && t < b + w);
  };
}

// A single gated green (a decay) restarts on every trigger. Button + pot
// turns re-trigger off: a trigger during the decay is ignored. The LED then
// blinks dim red.
UT_TEST(ButtonAndPotToggleRetrigger) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  m.Patch(1, Module::Low());  // a dummy cable: the green stays single
  m.Patch(0, Module::Low());
  Settle(&m);

  auto second_trigger = [&m](float* before, float* after) {
    m.Patch(0, TwoTriggers(m, 0.01f, 0.2f));
    Recording r = m.Run(0.3f);
    *before = r.at(Samples(0.195f), 0);
    *after = r.at(Samples(0.21f), 0);
    m.Run(3.0f);
  };

  float before = 0.0f;
  float after = 0.0f;
  second_trigger(&before, &after);
  UT_ASSERT_TRUE(before < 7.0f);
  UT_ASSERT_TRUE(after > 7.5f);
  Recording r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) == 0.0f);

  m.HoldAndWigglePot(0);
  second_trigger(&before, &after);
  UT_ASSERT_TRUE(before < 7.0f);
  UT_ASSERT_TRUE(after < before);
  r = m.Run(2.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) > 0.0f);
  return 0;
}

// Advanced mode, single unpatched green (rise & fall slew of the CV): in its
// default (unipolar) state it rectifies the CV, as an envelope follower;
// button + pot turns the rectifier off.
UT_TEST(ButtonAndPotToggleRectification) {
  Module m;
  Start(&m, MULTI_MODE_STAGES_ADVANCED);
  m.Slider(0, 0.0f);  // fall: fast
  m.Pot(0, 0.0f);     // rise: fast
  m.Cv(0, -3.0f);
  Settle(&m);
  Recording r = m.Run(0.5f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 3.0f, 0.02f);

  m.HoldAndWigglePot(0);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.last(0), -3.0f, 0.02f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) > 0.0f);
  m.Cv(0, 2.0f);
  r = m.Run(0.5f);
  UT_ASSERT_FLOAT_EQ(r.last(0), 2.0f, 0.02f);
  return 0;
}

// Advanced mode, single unpatched looping yellow: an attenuator of its CV
// input (pot), plus the slider as offset. Bipolar (button + pot), the pot
// attenuverts. In the basic segment generator the same segment is a slew,
// and the pot does not change the level.
UT_TEST(LoopingYellowAttenuverts) {
  Module m;
  Start(&m, MULTI_MODE_STAGES_ADVANCED);
  m.Slider(1, 0.0f);
  m.Cv(1, 4.0f);
  Settle(&m);
  m.Tap(1);
  m.LongPress(1);
  const float pots[] = { 0.5f, 1.0f, 0.0f };
  const float unipolar[] = { 2.0f, 4.0f, 0.0f };
  for (int i = 0; i < 3; ++i) {
    m.Pot(1, pots[i]);
    Recording r = m.Run(0.5f);
    UT_ASSERT_FLOAT_EQ(r.last(1), unipolar[i], 0.02f);
  }

  m.HoldAndWigglePot(1);
  m.Slider(1, 0.5f);  // bipolar slider: -8 V..+8 V, so no offset here
  const float bipolar_pots[] = { 0.0f, 0.25f, 1.0f };
  const float bipolar[] = { -4.0f, -2.0f, 4.0f };
  for (int i = 0; i < 3; ++i) {
    m.Pot(1, bipolar_pots[i]);
    Recording r = m.Run(1.0f);
    UT_ASSERT_FLOAT_EQ(r.last(1), bipolar[i], 0.02f);
  }

  Module basic;
  Start(&basic, MULTI_MODE_STAGES);
  basic.Slider(1, 0.0f);
  basic.Cv(1, 4.0f);
  Settle(&basic);
  basic.Tap(1);
  basic.LongPress(1);
  for (float pot : { 0.0f, 0.5f }) {
    basic.Pot(1, pot);
    Recording r = basic.Run(2.0f);
    UT_ASSERT_FLOAT_EQ(r.last(1), 4.0f, 0.02f);
  }
  return 0;
}

// A single gated looping red passes each gate with a probability set by its
// pot (README: "probabilistic gates"), in both segment generator modes.
UT_TEST(LoopingRedGatesWithProbability) {
  for (MultiMode mode : { MULTI_MODE_STAGES, MULTI_MODE_STAGES_ADVANCED }) {
    Module m;
    Start(&m, mode);
    m.Slider(0, 0.75f);
    Settle(&m);
    TapTimes(&m, 0, 2);
    m.LongPress(0);
    m.Patch(1, Module::Low());  // a dummy cable: the red stays single
    m.Patch(0, Module::Low());
    m.Run(0.5f);

    auto passed = [&m](float pot) {
      m.Pot(0, pot);
      m.Run(0.5f);
      m.Patch(0, m.Clock(10.0f, 0.03f));
      int n = 0;
      for (int i = 0; i < 40; ++i) {
        Recording r = m.Run(0.1f);
        const float v = r.at(Samples(0.015f), 0);
        UT_ASSERT_TRUE(Near(v, 6.0f, 0.02f) || Near(v, 0.0f, 0.02f));
        n += Near(v, 6.0f, 0.02f);
      }
      m.Patch(0, Module::Low());
      return n;
    };
    UT_ASSERT_EQ(passed(1.0f), 40);
    UT_ASSERT_EQ(passed(0.0f), 0);
    const int half = passed(0.5f);
    UT_ASSERT_TRUE(half >= 10 && half <= 30);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// A random segment in a group.

// Advanced mode, a group: green (attack) - random - green (release). Each
// trigger alternately goes up to the random segment's level and holds, and
// releases. The random segment is a shift register (Turing machine), slider
// = probability of flipping the bit that loops around, pot = loop length.
// Returns the top bit of the held level for 16 attacks.
std::vector<int> ShiftRegisterBits(float slider, float pot) {
  Module m;
  Start(&m, MULTI_MODE_STAGES_ADVANCED);
  m.Slider(0, 0.1f);
  m.Pot(0, 0.5f);
  m.Slider(1, slider);
  m.Pot(1, pot);
  m.Slider(2, 0.1f);
  m.Pot(2, 0.5f);
  Settle(&m);
  TapTimes(&m, 1, 3);
  m.Patch(3, Module::Low());  // ends the group
  m.Patch(0, Module::Low());
  m.Run(1.5f);
  m.Patch(0, m.Clock(4.0f));
  std::vector<int> bits;
  for (int i = 0; i < 32; ++i) {
    Recording r = m.Run(0.25f);
    const float v = r.at(r.size() * 3 / 4, 0);
    if (i % 2 == 0) {
      bits.push_back(v >= 4.0f);
    } else if (fabsf(v) > 0.01f) {
      bits.push_back(-1);  // not released: fails below
    }
  }
  return bits;
}

// Is each bit the same as (or, with `same` false, the opposite of) the bit
// `n` places before it?
bool Every(const std::vector<int>& bits, int n, bool same) {
  for (size_t i = n; i < bits.size(); ++i) {
    if ((bits[i] == bits[i - n]) != same) return false;
  }
  return true;
}

bool Constant(const std::vector<int>& bits) {
  for (int b : bits) if (b != bits[0]) return false;
  return true;
}

// README: at slider 0 the loop is locked (it repeats every `pot` steps), at
// 1 the looping bit always flips (twice the length), in between it changes.
// `bits(slider, pot)` returns the top bit of the random segment's level on 16
// successive visits.
int CheckShiftRegister(std::function<std::vector<int>(float, float)> bits) {
  std::vector<int> locked3 = bits(0.0f, 0.15f);  // 3 steps
  UT_ASSERT_EQ(locked3.size(), 16u);
  UT_ASSERT_TRUE(Every(locked3, 3, true));
  UT_ASSERT_TRUE(!Constant(locked3));

  std::vector<int> locked5 = bits(0.0f, 0.3f);  // 5 steps
  UT_ASSERT_TRUE(Every(locked5, 5, true));
  UT_ASSERT_TRUE(!Every(locked5, 3, true));

  std::vector<int> flipped = bits(1.0f, 0.15f);
  UT_ASSERT_TRUE(Every(flipped, 3, false));

  std::vector<int> random = bits(0.5f, 0.15f);
  UT_ASSERT_TRUE(!Every(random, 3, true) && !Every(random, 3, false));
  return 0;
}

UT_TEST(RandomSegmentInGroupIsShiftRegister) {
  return CheckShiftRegister(ShiftRegisterBits);
}

// Advanced mode, a sequencer: clocked red, then a random step and a yellow
// step (0 V). The sequencer alternates between the two steps; the second
// segment's output (8 V while its step plays) tells when the random step is
// playing. Returns the top bit of its level on 16 visits.
std::vector<int> SequencerShiftRegisterBits(float slider, float pot) {
  Module m;
  Start(&m, MULTI_MODE_STAGES_ADVANCED);
  m.Slider(0, 0.0f);  // no reset
  m.Pot(0, 0.0f);     // direction: up
  m.Slider(1, slider);
  m.Pot(1, pot);
  m.Slider(2, 0.0f);
  Settle(&m);
  TapTimes(&m, 0, 2);
  TapTimes(&m, 1, 3);
  m.Tap(2);
  m.Patch(3, Module::Low());  // ends the group
  m.Patch(0, Module::Low());
  m.Run(1.5f);
  m.Patch(0, m.Clock(4.0f));
  std::vector<int> bits;
  for (int i = 0; i < 32; ++i) {
    Recording r = m.Run(0.25f);
    const Frame f = r.volts[r.size() * 3 / 4];
    if (Near(f[1], 8.0f, 0.01f)) bits.push_back(f[0] >= 4.0f);
  }
  return bits;
}

// The same shift register as a step of a sequencer (README: a non-looping
// random segment in a group "will act like a step segment with a Turing
// Machine as input").
//
// FAILS on the current firmware: ProcessSequencer() passes the raw pot and
// slider values to advance_tm(), which since commit 3370ea89 expects
// tm_steps() / tm_prob() of them (as ProcessMultiSegment() passes). The step
// count becomes 0, segment_generator.cc:163 shifts by steps - 1 (UBSan:
// "shift exponent too large"), and the register only shifts in zeros: a
// locked loop halves its level on every visit down to 0 V.
UT_TEST(RandomStepInSequencerIsShiftRegister) {
  return CheckShiftRegister(SequencerShiftRegisterBits);
}

// ---------------------------------------------------------------------------
// Independent envelopes, reached with the buttons.

// Holding the third button for 5 s selects six independent envelopes: the
// selected envelope's LED is yellow while idle, the others are off, and a tap
// selects another envelope. The fourth button goes to six identical
// envelopes, whose LEDs are off while idle.
UT_TEST(HoldingButtonThreeSelectsIndependentEnvelopes) {
  Module m;
  Start(&m, MULTI_MODE_STAGES);
  Settle(&m);
  m.Press(2);
  m.Run(5.2f);
  m.Release(2);
  m.Run(2.0f);
  UT_ASSERT_EQ(FlashState().multimode, MULTI_MODE_SIX_INDEPENDENT_EGS);
  Recording r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_YELLOW) > 0.95f);
  for (int ch = 1; ch < kChannels; ++ch) {
    UT_ASSERT_TRUE(r.LedOn(kTypeLed[ch]) < 0.01f);
  }

  m.Tap(4);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[4], LED_COLOR_YELLOW) > 0.95f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[0]) < 0.01f);

  m.Press(3);
  m.Run(5.2f);
  m.Release(3);
  m.Run(2.0f);
  UT_ASSERT_EQ(FlashState().multimode, MULTI_MODE_SIX_IDENTICAL_EGS);
  r = m.Run(1.0f);
  for (int ch = 0; ch < kChannels; ++ch) {
    UT_ASSERT_TRUE(r.LedOn(kTypeLed[ch]) < 0.01f);
  }
  return 0;
}

int main() {
  UT_RUN_TEST(PowerOnShowsModeThenStartsUnpatchedSegments);
  UT_RUN_TEST(TapCyclesGreenYellowRed);
  UT_RUN_TEST(AdvancedModeAddsRandomSegmentType);
  UT_RUN_TEST(LongPressTurnsGreenIntoLfoAndBack);
  UT_RUN_TEST(HoldingFiveSecondsSwitchesMode);
  UT_RUN_TEST(SavesOneSecondAfterLastChangeWithBlink);
  UT_RUN_TEST(SetupSurvivesPowerCycle);
  UT_RUN_TEST(ButtonAndPotTogglePolarity);
  UT_RUN_TEST(HeldButtonLocksSliderThenGlides);
  UT_RUN_TEST(ButtonAndSliderSetLfoRange);
  UT_RUN_TEST(ButtonAndSliderSetEnvelopeTimeRange);
  UT_RUN_TEST(ButtonAndSliderQuantizeStep);
  UT_RUN_TEST(BipolarStepCoversPlusMinusEightVolts);
  UT_RUN_TEST(HoldingButtonWhilePatchingMakesResettableLfo);
  UT_RUN_TEST(RedAndYellowsMakeASequencer);
  UT_RUN_TEST(GreenHeadedSequencerPlaysSemitones);
  UT_RUN_TEST(TwoButtonsSetSequencerLoop);
  UT_RUN_TEST(UnpluggingKeepsGroupForTwoSeconds);
  UT_RUN_TEST(RampsTrackNeighbourLevels);
  UT_RUN_TEST(ButtonOneAtPowerOnTogglesColorBlindMode);
  UT_RUN_TEST(SlowLfoModeDividesLfoFrequencyByEight);
  UT_RUN_TEST(SequencerDirections);
  UT_RUN_TEST(AddressableSequencer);
  UT_RUN_TEST(FirstSliderResetsSequencer);
  UT_RUN_TEST(ButtonAndPotToggleRetrigger);
  UT_RUN_TEST(ButtonAndPotToggleRectification);
  UT_RUN_TEST(LoopingYellowAttenuverts);
  UT_RUN_TEST(LoopingRedGatesWithProbability);
  UT_RUN_TEST(RandomSegmentInGroupIsShiftRegister);
  UT_RUN_TEST(RandomStepInSequencerIsShiftRegister);
  UT_RUN_TEST(HoldingButtonThreeSelectsIndependentEnvelopes);
  return UT_RESULT();
}
