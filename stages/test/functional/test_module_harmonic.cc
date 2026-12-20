// Functional tests of a whole Stages module in the harmonic oscillator modes
// ("Ouroboros", buttons 5 and 6 held for 5 s).
//
// Like test_module_segments.cc, these run the real firmware on a test panel
// (module.h) and only use the knobs, buttons and jacks, checking the
// behaviour described in stages/README.md:
//  - 1st column: slider = coarse pitch, pot = fine tune, CV = 1 V/oct, output
//    = the mix of all partials.
//  - Columns 2-6: pot = harmonic ratio, slider + CV = volume in the mix, gate
//    = strum (alternate mode: slider = ratio, pot = volume).
//  - Buttons pick the waveshape; button + slider picks the ranges.

#include <cmath>
#include <vector>

#include "stages/test/functional/module.h"
#include "stages/test/unit/unit_test.h"

using namespace module_test;

namespace {

const float kC4 = 261.6255f;

// Harmonic ratios of the default (middle) range, selected by the pot.
const float kRatios[] = {
  0.25f, 0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 8.0f };

// Pot position selecting entry `index` of a ratio table of `n` entries.
// The pot is split in n - 1 zones; a little into a zone it snaps to the
// zone's ratio (the middle of a zone crossfades to the next ratio).
float RatioPot(int index, int n = 11) {
  return (index + 0.2f) / (n - 1.001f);
}

void Settle(Module* m) { m->Run(0.5f); }

bool Near(float a, float b, float tolerance = 0.03f) {
  return fabsf(a - b) <= tolerance;
}

// A module in harmonic oscillator mode: root at middle C, all partials
// silent (sliders down) on ratio 1.
void Start(Module* m, MultiMode mode = MULTI_MODE_OUROBOROS) {
  FactoryFlash(mode);
  m->Slider(0, 0.5f);
  m->Pot(0, 0.5f);
  for (int ch = 1; ch < kChannels; ++ch) {
    m->Slider(ch, 0.0f);
    m->Pot(ch, RatioPot(2));
  }
  m->Boot();
}

// Peak level over RMS level: 1 for a square, 1.41 for a sine, 1.73 for a
// triangle or a saw.
float CrestFactor(const Recording& r, int ch) {
  const float mean = r.Mean(ch);
  return std::max(r.Max(ch) - mean, mean - r.Min(ch)) / r.Rms(ch);
}

// Fraction of the time the output is above the midpoint of its range: the
// duty cycle of a pulse.
float Duty(const Recording& r, int ch) {
  const float mid = 0.5f * (r.Min(ch) + r.Max(ch));
  size_t high = 0;
  for (size_t i = 0; i < r.size(); ++i) high += r.at(i, ch) > mid;
  return static_cast<float>(high) / r.size();
}

// Fraction of the time the output is rising: 1/2 for symmetric waves, close
// to 0 or 1 for a saw.
float Rising(const Recording& r, int ch) {
  size_t rising = 0;
  for (size_t i = 1; i < r.size(); ++i) rising += r.at(i, ch) > r.at(i - 1, ch);
  return static_cast<float>(rising) / (r.size() - 1);
}

}  // namespace

// The first column sets the root: slider = coarse (8 octaves), pot = fine
// (+/- 1 semitone), CV = 1 V/oct. With all partials silent, the mix output is
// the root alone.
UT_TEST(RootPitchFromSliderPotAndCv) {
  Module m;
  Start(&m);
  Recording r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kC4, 0.3f);

  m.Pot(0, 1.0f);
  Settle(&m);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kC4 * powf(2.0f, 1.0f / 12.0f), 0.3f);

  m.Pot(0, 0.5f);
  m.Cv(0, 1.0f);
  Settle(&m);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), 2.0f * kC4, 0.6f);

  m.Cv(0, 0.0f);
  m.Slider(0, 0.5f - 12.0f / 96.0f);
  Settle(&m);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), 0.5f * kC4, 0.2f);
  return 0;
}

// Each partial's pot picks its ratio to the root, which its own output plays
// whatever its volume.
UT_TEST(PotPicksHarmonicRatio) {
  Module m;
  Start(&m);
  const int index[] = { 0, 3, 4, 5, 9 };  // 1/4, 3/2, 2, 3, 8
  for (int ch = 1; ch < kChannels; ++ch) m.Pot(ch, RatioPot(index[ch - 1]));
  Settle(&m);
  Recording r = m.Run(2.0f);
  for (int ch = 1; ch < kChannels; ++ch) {
    const float expected = kC4 * kRatios[index[ch - 1]];
    UT_ASSERT_FLOAT_EQ(r.Frequency(ch), expected, expected * 0.002f);
  }
  return 0;
}

// In the audio range a partial's slider sets its volume in the mix only (its
// own output stays at full level), and its slider LED shows whether it is
// heard.
UT_TEST(SliderSetsVolumeInMixOnly) {
  Module m;
  Start(&m);
  m.Pot(1, RatioPot(4));  // x2
  Settle(&m);
  Recording silent = m.Run(1.0f);
  UT_ASSERT_TRUE(silent.Component(0, 2.0f * kC4) < 0.01f);
  UT_ASSERT_TRUE(silent.Component(0, kC4) > 1.0f);
  UT_ASSERT_TRUE(silent.LedOn(kSliderLed[1]) == 0.0f);

  m.Slider(1, 1.0f);
  Settle(&m);
  Recording loud = m.Run(1.0f);
  UT_ASSERT_TRUE(loud.Component(0, 2.0f * kC4) > 1.0f);
  UT_ASSERT_TRUE(loud.LedOn(kSliderLed[1]) > 0.99f);
  UT_ASSERT_FLOAT_EQ(loud.Rms(1), silent.Rms(1), 0.01f);
  UT_ASSERT_TRUE(loud.Rms(1) > 1.0f);

  // Half way: a quarter of the power (the volume is squared).
  m.Slider(1, 0.5f);
  Settle(&m);
  Recording half = m.Run(1.0f);
  const float ratio =
      half.Component(0, 2.0f * kC4) / loud.Component(0, 2.0f * kC4);
  UT_ASSERT_FLOAT_EQ(ratio, (0.49f * 0.49f) / (0.99f * 0.99f), 0.02f);
  return 0;
}

// Buttons cycle the waveshape: sine (green), triangle (yellow), square
// (red). A long press switches to the other set, shown by flashing LEDs:
// saw, small pulse, smaller pulse. The choice is saved.
UT_TEST(ButtonsPickWaveshape) {
  Module m;
  Start(&m);
  m.Slider(1, 1.0f);
  Settle(&m);

  Recording r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(CrestFactor(r, 1), sqrtf(2.0f), 0.05f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_GREEN) > 0.95f);

  m.Tap(1);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(CrestFactor(r, 1), sqrtf(3.0f), 0.05f);
  UT_ASSERT_FLOAT_EQ(Rising(r, 1), 0.5f, 0.02f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_YELLOW) > 0.8f);

  m.Tap(1);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(CrestFactor(r, 1) < 1.2f);
  UT_ASSERT_FLOAT_EQ(Duty(r, 1), 0.5f, 0.02f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_RED) > 0.8f);

  m.Tap(1);  // back to sine
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(CrestFactor(r, 1), sqrtf(2.0f), 0.05f);

  m.LongPress(1);  // saw
  r = m.Run(2.0f);
  UT_ASSERT_TRUE(Rising(r, 1) > 0.9f || Rising(r, 1) < 0.1f);
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_GREEN) > 0.2f);
  UT_ASSERT_TRUE(r.LedOn(kTypeLed[1]) < 0.8f);  // flashing

  m.Tap(1);  // small pulse
  r = m.Run(1.0f);
  const float duty75 = Duty(r, 1);
  UT_ASSERT_TRUE(Near(duty75, 0.75f) || Near(duty75, 0.25f));
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_YELLOW) > 0.2f);

  m.Tap(1);  // smaller pulse
  r = m.Run(1.0f);
  const float duty90 = Duty(r, 1);
  UT_ASSERT_TRUE(Near(duty90, 0.9f) || Near(duty90, 0.1f));
  UT_ASSERT_TRUE(r.LedFraction(kTypeLed[1], LED_COLOR_RED) > 0.2f);

  // Saved: after a power cycle the partial is still the smaller pulse.
  m.Run(1.5f);
  m.PowerOn();
  m.Run(1.0f);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(Near(Duty(r, 1), duty90));
  // The other columns kept the sine.
  UT_ASSERT_FLOAT_EQ(CrestFactor(r, 2), sqrtf(2.0f), 0.05f);
  return 0;
}

// The first button + first slider set the frequency range of the whole mode:
// top = audio (default), middle = LFOs 1/128 as fast, bottom = 1/2048.
UT_TEST(ButtonAndSliderSetRootRange) {
  Module m;
  Start(&m);
  m.HoldAndMoveSlider(0, 0.6f);
  m.Run(1.0f);
  Recording r = m.Run(4.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kC4 / 128.0f, 0.02f);

  m.HoldAndMoveSlider(0, 0.1f);
  m.Run(1.0f);
  r = m.Run(24.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kC4 / 2048.0f, 0.004f);

  m.HoldAndMoveSlider(0, 0.9f);
  m.Run(1.0f);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(0), kC4, 0.3f);
  return 0;
}

// In an LFO range the volume also scales each partial's own output (to use
// them as attenuated LFOs).
UT_TEST(LfoRangeVolumeScalesOwnOutput) {
  Module m;
  Start(&m);
  m.HoldAndMoveSlider(0, 0.6f);
  m.Slider(1, 1.0f);
  m.Slider(2, 0.5f);
  m.Run(1.0f);
  Recording r = m.Run(4.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(1), kC4 / 128.0f, 0.02f);
  const float full = r.Max(1) - r.Min(1);
  const float half = r.Max(2) - r.Min(2);
  UT_ASSERT_TRUE(full > 8.0f);
  UT_ASSERT_FLOAT_EQ(half / full, 0.49f / 0.99f, 0.02f);
  return 0;
}

// In an LFO range a trigger on a partial's gate restarts that LFO; a trigger
// on the first gate restarts all of them.
UT_TEST(LfoRangeGateResetsPhase) {
  Module m;
  Start(&m);
  m.HoldAndMoveSlider(0, 0.6f);
  m.Slider(1, 1.0f);
  m.Slider(2, 1.0f);
  m.Run(1.0f);

  // Level 5 ms after each trigger (every 1.3 s, not a multiple of the LFO
  // period of 0.49 s).
  auto levels_after_triggers = [&m](int trigger_ch, int ch) {
    m.Patch(trigger_ch, m.Low());  // let the jack detect the cable first
    m.Run(0.3f);
    m.Patch(trigger_ch, m.Clock(1.0f / 1.3f));
    std::vector<float> levels;
    for (int i = 0; i < 4; ++i) {
      Recording r = m.Run(1.3f);
      levels.push_back(r.at(Samples(0.005f), ch));
    }
    m.Unpatch(trigger_ch);
    m.Run(0.5f);
    return levels;
  };

  std::vector<float> l = levels_after_triggers(1, 1);
  for (float v : l) UT_ASSERT_FLOAT_EQ(v, l[0], 0.05f);
  // The other partial was not reset: its level differs from trigger to
  // trigger.
  l = levels_after_triggers(1, 2);
  UT_ASSERT_TRUE(fabsf(l[1] - l[0]) > 0.2f || fabsf(l[2] - l[1]) > 0.2f);

  // The first gate resets every partial.
  l = levels_after_triggers(0, 2);
  for (float v : l) UT_ASSERT_FLOAT_EQ(v, l[0], 0.05f);
  return 0;
}

// A trigger on a partial's gate strums it: its volume in the mix jumps up
// and decays within a second or so; its own output is unchanged. A cable
// without triggers keeps the partial out of the mix (README tip).
UT_TEST(GateStrumsPartialInMix) {
  Module m;
  Start(&m);
  m.Pot(1, RatioPot(4));  // x2
  m.Slider(1, 1.0f);
  Settle(&m);
  const float steady = m.Run(0.5f).Component(0, 2.0f * kC4);

  m.Patch(1, m.Low());
  m.Run(2.0f);
  Recording r = m.Run(0.5f);
  UT_ASSERT_TRUE(r.Component(0, 2.0f * kC4) < 0.02f * steady);
  UT_ASSERT_TRUE(r.Rms(1) > 1.0f);  // its own output still plays

  m.Patch(1, m.GateAt(0.0f, 0.005f));
  r = m.Run(2.0f);
  const float attack = r.Slice(0.005f, 0.025f).Component(0, 2.0f * kC4);
  const float tail = r.Slice(1.5f, 2.0f).Component(0, 2.0f * kC4);
  UT_ASSERT_TRUE(attack > 0.9f * steady && attack <= 1.01f * steady);
  UT_ASSERT_TRUE(tail < 0.1f * steady);
  return 0;
}

// Each partial's button + slider picks its set of ratios: top = 1x..16x,
// bottom = 1/16x..1x. Changing the root's range resets them to the default.
UT_TEST(ButtonAndSliderSetHarmonicRange) {
  Module m;
  Start(&m);
  m.Pot(1, RatioPot(6, 17));  // 7th entry
  Settle(&m);

  m.HoldAndMoveSlider(1, 0.9f);
  m.Run(1.0f);
  Recording r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(1), 7.0f * kC4, 7.0f * kC4 * 0.002f);

  m.HoldAndMoveSlider(1, 0.1f);
  m.Run(1.0f);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(1), kC4 / 10.0f, 0.1f);

  // Root range to LFO and back: the partial is on the default ratios again
  // (the 7th of 11: 4x).
  m.Pot(1, RatioPot(6));
  m.HoldAndMoveSlider(0, 0.6f);
  m.HoldAndMoveSlider(0, 0.9f);
  m.Run(1.0f);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(1), 4.0f * kC4, 4.0f * kC4 * 0.002f);
  return 0;
}

// Alternate controls: the partials' sliders (and CV) pick the ratio and their
// pots the volume.
UT_TEST(AlternateModeSwapsSliderAndPot) {
  Module m;
  FactoryFlash(MULTI_MODE_OUROBOROS_ALTERNATE);
  m.Slider(0, 0.5f);
  m.Pot(0, 0.5f);
  m.Slider(1, RatioPot(5));  // x3
  m.Pot(1, 0.0f);
  m.Boot();
  Recording r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(1), 3.0f * kC4, 3.0f * kC4 * 0.002f);
  UT_ASSERT_TRUE(r.Component(0, 3.0f * kC4) < 0.01f);

  m.Pot(1, 1.0f);
  Settle(&m);
  r = m.Run(1.0f);
  UT_ASSERT_TRUE(r.Component(0, 3.0f * kC4) > 1.0f);

  // CV moves the ratio: +1/10 of the range (0.8 V) is the next ratio, x4.
  m.Cv(1, 8.0f * (RatioPot(6) - RatioPot(5)));
  Settle(&m);
  r = m.Run(1.0f);
  UT_ASSERT_FLOAT_EQ(r.Frequency(1), 4.0f * kC4, 4.0f * kC4 * 0.002f);
  return 0;
}

int main() {
  UT_RUN_TEST(RootPitchFromSliderPotAndCv);
  UT_RUN_TEST(PotPicksHarmonicRatio);
  UT_RUN_TEST(SliderSetsVolumeInMixOnly);
  UT_RUN_TEST(ButtonsPickWaveshape);
  UT_RUN_TEST(ButtonAndSliderSetRootRange);
  UT_RUN_TEST(LfoRangeVolumeScalesOwnOutput);
  UT_RUN_TEST(LfoRangeGateResetsPhase);
  UT_RUN_TEST(GateStrumsPartialInMix);
  UT_RUN_TEST(ButtonAndSliderSetHarmonicRange);
  UT_RUN_TEST(AlternateModeSwapsSliderAndPot);
  return UT_RESULT();
}
