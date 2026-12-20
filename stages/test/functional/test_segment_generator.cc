// Functional tests for the segment generator modes of the bipolar firmware.
//
// Each test sets up one Stages channel the way the firmware does (stages.cc,
// chain_state.cc): a zeroed SegmentGenerator (it is a global on the module),
// Init(), ConfigureSingleSegment() when the gate input is unpatched or
// Configure() when it is patched, parameters once per 8-sample block, then
// Process() on the block. The tests only look at what comes out of the
// channel (level, phase, timing) and compare it with the behaviour described
// in stages/README.md.
//
// Output levels: 1.0 is 8 V. Unipolar segments go from 0 to 1.0 (0..8 V),
// bipolar segments from -5/8 to +5/8 (-5..+5 V).

#include <cmath>
#include <cstring>
#include <functional>
#include <vector>

#include "stages/io_buffer.h"
#include "stages/quantizer.h"
#include "stages/segment_generator.h"
#include "stages/test/unit/unit_test.h"
#include "stmlib/utils/gate_flags.h"
#include "stmlib/utils/random.h"

using namespace stages;
using namespace stmlib;

namespace {

const float kBipolarMax = 5.0f / 8.0f;  // +5 V

// The default LFO frequency with the slider in the middle (Hz).
const float kDefaultLfoHz = 2.0439497f;

size_t Seconds(float s) {
  return static_cast<size_t>(s * kSampleRate);
}

segment::Configuration Config(
    segment::Type type,
    bool loop,
    bool bipolar = false,
    segment::FreqRange range = segment::RANGE_DEFAULT,
    int quant_scale = 0,
    bool reset_on_gate = false) {
  segment::Configuration c = {
    type, loop, bipolar, range, quant_scale, reset_on_gate };
  return c;
}

// Gate input patterns, as a function of the time in samples.
typedef std::function<bool(size_t)> GateFn;

GateFn NoGate() {
  return [](size_t) { return false; };
}

GateFn Clock(size_t period, size_t width, size_t start = 0) {
  return [=](size_t t) {
    return t >= start && (t - start) % period < width;
  };
}

GateFn Pulse(size_t start, size_t width) {
  return [=](size_t t) { return t >= start && t < start + width; };
}

GateFn Pulses(std::vector<size_t> starts, size_t width) {
  return [=](size_t t) {
    for (size_t s : starts) {
      if (t >= s && t < s + width) return true;
    }
    return false;
  };
}

// One channel of the module in a segment generator mode.
class Channel {
 public:
  Channel(MultiMode mode) {
    memset(static_cast<void*>(&generator_), 0, sizeof(generator_));
    note_quantizer_.Init(13, 0.03f, false);  // as in stages.cc
    generator_.Init(mode, &note_quantizer_);
    generator_.SetMode(mode);
    patched_ = false;
    now_ = 0;
    previous_flags_ = GATE_FLAG_LOW;
    gate_ = NoGate();
    for (int i = 0; i < kMaxNumLocalSegments; ++i) {
      primary_[i] = secondary_[i] = 0.0f;
    }
    cv_ = slider_ = 0.0f;
  }

  // Nothing patched in the gate input: a single, free-running segment.
  void ConfigureUnpatched(const segment::Configuration& c) {
    patched_ = false;
    generator_.ConfigureSingleSegment(false, c);
  }

  // A cable in the gate input: a single segment or a group of segments.
  void ConfigurePatched(const segment::Configuration* c, int num_segments) {
    patched_ = true;
    generator_.Configure(true, c, num_segments);
  }

  void ConfigurePatched(const segment::Configuration& c) {
    ConfigurePatched(&c, 1);
  }

  // primary: slider (+ CV); secondary: pot.
  void set_parameters(int segment, float primary, float secondary) {
    primary_[segment] = primary;
    secondary_[segment] = secondary;
  }

  // The raw CV input and slider, used by the rise and fall slew.
  void set_cv_and_slider(float cv, float slider) {
    cv_ = cv;
    slider_ = slider;
  }

  void set_gate(GateFn gate) { gate_ = gate; }

  size_t now() const { return now_; }

  // Runs for at least `samples` samples (whole blocks) and returns the output.
  std::vector<SegmentGenerator::Output> Run(size_t samples) {
    std::vector<SegmentGenerator::Output> result;
    while (result.size() < samples) {
      // Like ChainState::BindLocalParameters: the module's own six segments.
      for (int i = 0; i < kMaxNumLocalSegments; ++i) {
        generator_.set_segment_parameters(
            i, primary_[i], secondary_[i], i == 0 ? cv_ : 0.0f,
            i == 0 ? slider_ : 0.0f);
      }
      GateFlags flags[kBlockSize];
      for (size_t i = 0; i < kBlockSize; ++i) {
        flags[i] = patched_
            ? ExtractGateFlags(previous_flags_, gate_(now_ + i))
            : GATE_FLAG_LOW;
        previous_flags_ = flags[i];
      }
      SegmentGenerator::Output out[kBlockSize];
      memset(static_cast<void*>(out), 0, sizeof(out));
      generator_.Process(flags, out, kBlockSize);
      result.insert(result.end(), out, out + kBlockSize);
      now_ += kBlockSize;
    }
    return result;
  }

  float RunAndGetLast(size_t samples) {
    return Run(samples).back().value;
  }

 private:
  SegmentGenerator generator_;
  HysteresisQuantizer2 note_quantizer_;
  bool patched_;
  size_t now_;
  GateFlags previous_flags_;
  GateFn gate_;
  float primary_[kMaxNumLocalSegments];
  float secondary_[kMaxNumLocalSegments];
  float cv_;
  float slider_;
};

typedef std::vector<SegmentGenerator::Output> Outputs;

float MinValue(const Outputs& o) {
  float m = o[0].value;
  for (const auto& x : o) m = std::min(m, x.value);
  return m;
}

float MaxValue(const Outputs& o) {
  float m = o[0].value;
  for (const auto& x : o) m = std::max(m, x.value);
  return m;
}

float MeanValue(const Outputs& o) {
  double sum = 0.0;
  for (const auto& x : o) sum += x.value;
  return static_cast<float>(sum / o.size());
}

bool AllFinite(const Outputs& o) {
  for (const auto& x : o) {
    if (!std::isfinite(x.value)) return false;
  }
  return true;
}

// Frequency (Hz) of an LFO, from the times at which its phase wraps around.
float PhaseFrequency(const Outputs& o) {
  long first = -1;
  long last = -1;
  int wraps = 0;
  for (size_t i = 1; i < o.size(); ++i) {
    if (o[i].phase < o[i - 1].phase - 0.5f) {
      if (first < 0) first = i;
      last = i;
      ++wraps;
    }
  }
  if (wraps < 2) return 0.0f;
  return (wraps - 1) * kSampleRate / static_cast<float>(last - first);
}

// Frequency (Hz) of a waveform, from its rising crossings of its mid level.
float WaveFrequency(const Outputs& o) {
  const float mid = 0.5f * (MinValue(o) + MaxValue(o));
  const float hysteresis = 0.1f * (MaxValue(o) - MinValue(o));
  bool high = o[0].value > mid;
  long first = -1;
  long last = -1;
  int crossings = 0;
  for (size_t i = 1; i < o.size(); ++i) {
    if (!high && o[i].value > mid + hysteresis) {
      high = true;
      if (first < 0) first = i;
      last = i;
      ++crossings;
    } else if (high && o[i].value < mid - hysteresis) {
      high = false;
    }
  }
  if (crossings < 2) return 0.0f;
  return (crossings - 1) * kSampleRate / static_cast<float>(last - first);
}

// Number of samples, from `from`, until the output first satisfies `cond`.
long SamplesUntil(const Outputs& o, size_t from, std::function<bool(float)> cond) {
  for (size_t i = from; i < o.size(); ++i) {
    if (cond(o[i].value)) return static_cast<long>(i - from);
  }
  return -1;
}

}  // namespace

// --- Green looping: LFO ----------------------------------------------------

UT_TEST(LfoFrequencyFollowsSlider) {
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigureUnpatched(Config(segment::TYPE_RAMP, true));

  ch.set_parameters(0, 0.5f, 0.5f);
  float f = PhaseFrequency(ch.Run(Seconds(12.0f)));
  UT_ASSERT_FLOAT_EQ(f, kDefaultLfoHz, 0.01f * kDefaultLfoHz);

  // 1/8 of the slider range is one octave.
  ch.set_parameters(0, 0.625f, 0.5f);
  f = PhaseFrequency(ch.Run(Seconds(12.0f)));
  UT_ASSERT_FLOAT_EQ(f, 2.0f * kDefaultLfoHz, 0.02f * kDefaultLfoHz);
  return 0;
}

UT_TEST(LfoFrequencyRanges) {
  // Button + slider selects the range: slow, default, fast or audio.
  struct { segment::FreqRange range; float hz; float seconds; } cases[] = {
    { segment::RANGE_SLOW, kDefaultLfoHz / 16.0f, 50.0f },
    { segment::RANGE_DEFAULT, kDefaultLfoHz, 10.0f },
    { segment::RANGE_FAST, kDefaultLfoHz * 64.0f, 1.0f },
  };
  for (const auto& c : cases) {
    Channel ch(MULTI_MODE_STAGES);
    ch.ConfigureUnpatched(Config(segment::TYPE_RAMP, true, false, c.range));
    ch.set_parameters(0, 0.5f, 0.5f);
    float f = PhaseFrequency(ch.Run(Seconds(c.seconds)));
    UT_ASSERT_FLOAT_EQ(f, c.hz, 0.01f * c.hz);
  }
  return 0;
}

UT_TEST(AudioRangeOscillatorIsMiddleC) {
  // The top of the range is the dedicated audio-rate oscillator; with the
  // slider in the middle it plays C4 (261.6 Hz).
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigureUnpatched(
      Config(segment::TYPE_RAMP, true, false, segment::RANGE_AUDIO));
  ch.set_parameters(0, 0.5f, 0.0f);
  ch.Run(Seconds(0.1f));
  Outputs o = ch.Run(Seconds(1.0f));
  UT_ASSERT_TRUE(AllFinite(o));
  UT_ASSERT_FLOAT_EQ(WaveFrequency(o), 261.63f, 0.01f * 261.63f);
  return 0;
}

UT_TEST(UnipolarLfoSpansZeroToEightVolts) {
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigureUnpatched(Config(segment::TYPE_RAMP, true));
  ch.set_parameters(0, 0.5f, 0.5f);
  Outputs o = ch.Run(Seconds(2.0f));
  UT_ASSERT_TRUE(MinValue(o) >= -0.001f && MinValue(o) < 0.01f);
  UT_ASSERT_TRUE(MaxValue(o) <= 1.001f && MaxValue(o) > 0.99f);
  return 0;
}

UT_TEST(BipolarLfoSwingsPlusMinusFiveVolts) {
  // Button + pot toggles polarity.
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigureUnpatched(Config(segment::TYPE_RAMP, true, true));
  ch.set_parameters(0, 0.5f, 0.5f);
  Outputs o = ch.Run(Seconds(2.0f));
  UT_ASSERT_FLOAT_EQ(MinValue(o), -kBipolarMax, 0.01f);
  UT_ASSERT_FLOAT_EQ(MaxValue(o), kBipolarMax, 0.01f);
  UT_ASSERT_FLOAT_EQ(MeanValue(o), 0.0f, 0.03f);
  return 0;
}

UT_TEST(LfoPotFullyClockwiseIsSquare) {
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigureUnpatched(Config(segment::TYPE_RAMP, true));
  ch.set_parameters(0, 0.5f, 1.0f);
  Outputs o = ch.Run(Seconds(2.0f));
  size_t at_rails = 0;
  for (const auto& x : o) {
    if (x.value < 0.02f || x.value > 0.98f) ++at_rails;
  }
  UT_ASSERT_TRUE(at_rails > 0.95f * o.size());
  return 0;
}

// --- Green gated looping: clocked LFO ------------------------------------

UT_TEST(ClockedLfoFollowsClockWithDivisionAndMultiplication) {
  // A 2 Hz clock. The slider picks the ratio: in the default range the
  // bottom divides by 4, the middle follows the clock, the top multiplies
  // by 4.
  const size_t period = Seconds(0.5f);
  struct { float slider; float hz; } cases[] = {
    { 0.0f, 0.5f },
    { 0.5f, 2.0f },
    { 1.0f, 8.0f },
  };
  for (const auto& c : cases) {
    Channel ch(MULTI_MODE_STAGES);
    ch.ConfigurePatched(Config(segment::TYPE_RAMP, true));
    ch.set_parameters(0, c.slider, 0.5f);
    ch.set_gate(Clock(period, period / 2, Seconds(0.1f)));
    ch.Run(Seconds(10.0f));  // lock on the clock
    float f = PhaseFrequency(ch.Run(Seconds(20.0f)));
    UT_ASSERT_FLOAT_EQ(f, c.hz, 0.01f * c.hz);
  }
  return 0;
}

UT_TEST(ResettableLfoRestartsOnEachTrigger) {
  // With the "reset" gate behaviour the LFO keeps its own frequency and the
  // gate input only restarts its cycle.
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigurePatched(Config(segment::TYPE_RAMP, true, false,
                             segment::RANGE_DEFAULT, 0, true));
  ch.set_parameters(0, 0.5f, 0.5f);
  std::vector<size_t> triggers = {
    Seconds(1.0f), Seconds(1.37f), Seconds(2.9f), Seconds(3.1f) };
  ch.set_gate(Pulses(triggers, 100));
  Outputs o = ch.Run(Seconds(4.0f));

  for (size_t t : triggers) {
    UT_ASSERT_FLOAT_EQ(o[t].phase, 0.0f, 1e-6f);
  }
  // Between triggers the phase advances at the LFO's own rate.
  const float expected = (Seconds(2.9f) - 1 - Seconds(1.37f)) *
      kDefaultLfoHz / kSampleRate;
  UT_ASSERT_FLOAT_EQ(o[Seconds(2.9f) - 1].phase,
                     expected - floorf(expected), 0.01f);
  return 0;
}

// --- Green gated: decay envelope and re-trigger -------------------------

namespace {

// Time (samples) for a single decay to fall from the top to 0.
long DecayLength(bool retrigger) {
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigurePatched(Config(segment::TYPE_RAMP, false, !retrigger));
  ch.set_parameters(0, 0.5f, 0.5f);
  ch.Run(Seconds(5.0f));  // let the power-on decay finish
  const size_t start = ch.now();
  ch.set_gate(Pulse(start, 100));
  Outputs o = ch.Run(Seconds(5.0f));
  return SamplesUntil(o, 0, [](float v) { return v <= 0.0f; });
}

}  // namespace

UT_TEST(DecayRestartsOnTriggerByDefault) {
  const long length = DecayLength(true);
  UT_ASSERT_TRUE(length > 0);

  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigurePatched(Config(segment::TYPE_RAMP, false));
  ch.set_parameters(0, 0.5f, 0.5f);
  ch.Run(Seconds(5.0f));
  const size_t start = ch.now();
  ch.set_gate(Pulses({ start, start + length / 2 }, 100));
  Outputs o = ch.Run(length);
  // Halfway down, the second trigger sends it back to the top.
  UT_ASSERT_FLOAT_EQ(o[length / 2 - 8].value, 0.5f, 0.05f);
  UT_ASSERT_TRUE(o[length / 2 + 8].value > 0.95f);
  return 0;
}

UT_TEST(DecayWithoutRetriggerIgnoresTriggersUntilDone) {
  // Button + pot on a ramp turns re-triggering off (DUSG/Maths style).
  const long length = DecayLength(false);
  UT_ASSERT_TRUE(length > 0);
  UT_ASSERT_TRUE(labs(length - DecayLength(true)) <= kBlockSize);

  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigurePatched(Config(segment::TYPE_RAMP, false, true));
  ch.set_parameters(0, 0.5f, 0.5f);
  ch.Run(Seconds(5.0f));
  const size_t start = ch.now();
  ch.set_gate(Pulses({ start, start + length / 2, start + length + 1000 },
                     100));
  Outputs o = ch.Run(length + 2000);
  // The trigger halfway down is ignored...
  UT_ASSERT_TRUE(o[length / 2 + 8].value < 0.55f);
  UT_ASSERT_FLOAT_EQ(o[length - 1].value, 0.0f, 0.01f);
  // ...but once the decay is over a trigger starts a new one.
  UT_ASSERT_TRUE(o[length + 1000 + 8].value > 0.95f);
  return 0;
}

// --- Red gated: timed pulse; red gated looping: gate generator ----------

UT_TEST(TimedPulseLastsLongerWithPotAndOutputsSliderLevel) {
  long lengths[2];
  const float pots[2] = { 0.3f, 0.6f };
  for (int i = 0; i < 2; ++i) {
    Channel ch(MULTI_MODE_STAGES);
    ch.ConfigurePatched(Config(segment::TYPE_HOLD, false));
    ch.set_parameters(0, 0.7f, pots[i]);
    ch.Run(Seconds(5.0f));
    const size_t start = ch.now();
    ch.set_gate(Pulse(start, 31));  // a 1 ms trigger
    Outputs o = ch.Run(Seconds(5.0f));
    UT_ASSERT_FLOAT_EQ(o[16].value, 0.7f, 0.001f);
    lengths[i] = SamplesUntil(o, 0, [](float v) { return v == 0.0f; });
    UT_ASSERT_TRUE(lengths[i] > 31);  // outlasts the trigger
  }
  UT_ASSERT_TRUE(lengths[1] > lengths[0]);
  return 0;
}

namespace {

// Number of gates, out of `n`, that come out of a gate generator.
int GatesPassed(MultiMode mode, float probability, int n) {
  Random::Seed(1234);
  Channel ch(mode);
  ch.ConfigurePatched(Config(segment::TYPE_HOLD, true));
  ch.set_parameters(0, 0.8f, probability);
  ch.Run(Seconds(0.1f));
  const size_t start = ch.now();
  const size_t period = 1000;
  ch.set_gate(Clock(period, period / 2, start));
  Outputs o = ch.Run(n * period);
  int passed = 0;
  for (int i = 0; i < n; ++i) {
    if (o[i * period + period / 4].value > 0.4f) ++passed;
  }
  return passed;
}

}  // namespace

UT_TEST(GateGeneratorPotSetsProbability) {
  // A single, looping, gated red segment: the pot is the probability that a
  // gate goes through (mini Branches). Same in both segment generator modes.
  MultiMode modes[] = { MULTI_MODE_STAGES, MULTI_MODE_STAGES_ADVANCED };
  for (MultiMode mode : modes) {
    UT_ASSERT_EQ(GatesPassed(mode, 1.0f, 200), 200);
    UT_ASSERT_EQ(GatesPassed(mode, 0.0f, 200), 0);
    int half = GatesPassed(mode, 0.5f, 200);
    UT_ASSERT_TRUE(half > 70 && half < 130);
  }
  return 0;
}

// --- Yellow ------------------------------------------------------------

UT_TEST(SampleAndHoldOnlyChangesOnTrigger) {
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigurePatched(Config(segment::TYPE_STEP, false));
  ch.set_parameters(0, 0.3f, 0.0f);
  ch.Run(Seconds(0.1f));
  ch.set_gate(Pulse(ch.now(), 100));
  UT_ASSERT_FLOAT_EQ(ch.RunAndGetLast(Seconds(0.05f)), 0.3f, 0.001f);

  ch.set_parameters(0, 0.7f, 0.0f);
  UT_ASSERT_FLOAT_EQ(ch.RunAndGetLast(Seconds(0.2f)), 0.3f, 0.001f);

  ch.set_gate(Pulse(ch.now(), 100));
  UT_ASSERT_FLOAT_EQ(ch.RunAndGetLast(Seconds(0.05f)), 0.7f, 0.001f);
  return 0;
}

UT_TEST(AdvancedLoopingStepAttenuatesInsteadOfSlewing) {
  // Single looping yellow: the basic mode slews (pot = time), the advanced
  // mode passes the level straight through (pot = attenuation, applied
  // before the generator).
  Channel basic(MULTI_MODE_STAGES);
  basic.ConfigureUnpatched(Config(segment::TYPE_STEP, true));
  basic.set_parameters(0, 0.6f, 0.9f);
  UT_ASSERT_TRUE(basic.RunAndGetLast(kBlockSize) < 0.1f);

  Channel advanced(MULTI_MODE_STAGES_ADVANCED);
  advanced.ConfigureUnpatched(Config(segment::TYPE_STEP, true));
  advanced.set_parameters(0, 0.6f, 0.9f);
  UT_ASSERT_FLOAT_EQ(advanced.RunAndGetLast(kBlockSize), 0.6f, 1e-6f);
  return 0;
}

// --- Green alone (advanced): rise and fall slew --------------------------

namespace {

Channel* NewSlew(bool bipolar, float rise_pot, float fall_slider) {
  Channel* ch = new Channel(MULTI_MODE_STAGES_ADVANCED);
  ch->ConfigureUnpatched(Config(segment::TYPE_RAMP, false, bipolar));
  ch->set_parameters(0, 0.0f, rise_pot);
  ch->set_cv_and_slider(0.0f, fall_slider);
  return ch;
}

// Samples to go from 0 to 90 % of a step on the CV input.
long RiseTime(float rise_pot, float fall_slider) {
  Channel* ch = NewSlew(false, rise_pot, fall_slider);
  ch->Run(Seconds(0.1f));
  ch->set_cv_and_slider(0.8f, fall_slider);
  Outputs o = ch->Run(Seconds(10.0f));
  delete ch;
  return SamplesUntil(o, 0, [](float v) { return v >= 0.72f; });
}

// Samples to go from the top to 10 % after the CV input drops to 0.
long FallTime(float rise_pot, float fall_slider) {
  Channel* ch = NewSlew(false, rise_pot, fall_slider);
  ch->set_cv_and_slider(0.8f, fall_slider);
  ch->Run(Seconds(10.0f));
  ch->set_cv_and_slider(0.0f, fall_slider);
  Outputs o = ch->Run(Seconds(10.0f));
  delete ch;
  return SamplesUntil(o, 0, [](float v) { return v <= 0.08f; });
}

}  // namespace

UT_TEST(SlewRiseTimeIsSetByPot) {
  long fast = RiseTime(0.2f, 0.5f);
  long slow = RiseTime(0.6f, 0.5f);
  UT_ASSERT_TRUE(fast > 0 && slow > 0);
  UT_ASSERT_TRUE(slow > 2 * fast);
  // The slider (fall) has no effect on rising.
  UT_ASSERT_TRUE(labs(RiseTime(0.6f, 0.1f) - slow) <= kBlockSize);
  return 0;
}

UT_TEST(SlewFallTimeIsSetBySlider) {
  long fast = FallTime(0.5f, 0.2f);
  long slow = FallTime(0.5f, 0.6f);
  UT_ASSERT_TRUE(fast > 0 && slow > 0);
  UT_ASSERT_TRUE(slow > 2 * fast);
  // The pot (rise) has no effect on falling.
  UT_ASSERT_TRUE(labs(FallTime(0.1f, 0.6f) - slow) <= kBlockSize);
  return 0;
}

UT_TEST(UnipolarSlewRectifiesBipolarPassesNegative) {
  // As an envelope follower the unipolar slew full-wave rectifies its input.
  Channel* uni = NewSlew(false, 0.0f, 0.0f);
  uni->set_cv_and_slider(-0.5f, 0.0f);
  UT_ASSERT_FLOAT_EQ(uni->RunAndGetLast(Seconds(1.0f)), 0.5f, 0.001f);
  delete uni;

  Channel* bi = NewSlew(true, 0.0f, 0.0f);
  bi->set_cv_and_slider(-0.5f, 0.0f);
  UT_ASSERT_FLOAT_EQ(bi->RunAndGetLast(Seconds(1.0f)), -0.5f, 0.001f);
  delete bi;
  return 0;
}

UT_TEST(BasicModeLoneGreenOutputsZero) {
  // The rise and fall slew is only in the advanced mode.
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigureUnpatched(Config(segment::TYPE_RAMP, false));
  ch.set_parameters(0, 0.7f, 0.5f);
  ch.set_cv_and_slider(0.7f, 0.5f);
  Outputs o = ch.Run(Seconds(0.5f));
  UT_ASSERT_EQ(MinValue(o), 0.0f);
  UT_ASSERT_EQ(MaxValue(o), 0.0f);
  return 0;
}

UT_TEST(BasicModeRandomSegmentsOutputZero) {
  // Random segments only exist in the advanced mode.
  bool loops[] = { false, true };
  for (bool loop : loops) {
    Channel ch(MULTI_MODE_STAGES);
    ch.ConfigureUnpatched(Config(segment::TYPE_TURING, loop));
    ch.set_parameters(0, 0.7f, 0.5f);
    Outputs o = ch.Run(Seconds(0.5f));
    UT_ASSERT_EQ(MaxValue(o), 0.0f);
    UT_ASSERT_EQ(MinValue(o), 0.0f);
  }
  return 0;
}

// --- Random segments (advanced) -----------------------------------------

namespace {

// The value after each of `n` clock pulses of a shift register segment.
std::vector<float> ShiftRegister(float probability, float steps_pot,
                                 bool bipolar, int quant_scale, int n) {
  Random::Seed(42);
  Channel ch(MULTI_MODE_STAGES_ADVANCED);
  ch.ConfigurePatched(Config(segment::TYPE_TURING, false, bipolar,
                             segment::RANGE_DEFAULT, quant_scale));
  ch.set_parameters(0, probability, steps_pot);
  ch.Run(Seconds(0.1f));
  const size_t period = 1000;
  ch.set_gate(Clock(period, period / 2, ch.now()));
  Outputs o = ch.Run(n * period);
  std::vector<float> values;
  for (int i = 0; i < n; ++i) {
    values.push_back(o[i * period + period / 4].value);
  }
  return values;
}

}  // namespace

UT_TEST(ShiftRegisterLockedRepeatsEveryStepsClocks) {
  // Slider fully down: the register is locked and loops; the pot sets the
  // loop length (0.25 -> 5 steps). The first 16 clocks shift out the
  // register's initial random content.
  std::vector<float> v = ShiftRegister(0.0f, 0.25f, false, 0, 60);
  for (size_t i = 16; i + 5 < v.size(); ++i) {
    UT_ASSERT_EQ(v[i], v[i + 5]);
  }
  return 0;
}

UT_TEST(ShiftRegisterFullyUpInvertsEachPass) {
  // Slider fully up: every bit is flipped as it comes around, so the loop
  // is twice as long and the second half is the inverse of the first.
  std::vector<float> v = ShiftRegister(1.0f, 0.25f, false, 0, 60);
  for (size_t i = 16; i + 10 < v.size(); ++i) {
    UT_ASSERT_EQ(v[i], v[i + 10]);
    UT_ASSERT_TRUE(v[i] != v[i + 5]);
  }
  return 0;
}

UT_TEST(ShiftRegisterStaysInRange) {
  std::vector<float> uni = ShiftRegister(0.5f, 1.0f, false, 0, 200);
  std::vector<float> bi = ShiftRegister(0.5f, 1.0f, true, 0, 200);
  float bi_min = 0.0f;
  for (size_t i = 0; i < uni.size(); ++i) {
    UT_ASSERT_TRUE(uni[i] >= 0.0f && uni[i] <= 1.0f);
    UT_ASSERT_TRUE(fabsf(bi[i]) <= kBipolarMax + 1e-6f);
    bi_min = std::min(bi_min, bi[i]);
  }
  UT_ASSERT_TRUE(bi_min < -0.2f);
  return 0;
}

UT_TEST(QuantizedShiftRegisterPlaysNotesOfTheScale) {
  // Button + slider picks a scale: 1 = semitones, 2 = major, 3 = pentatonic.
  // 1.0 is 8 octaves, so value * 96 is in semitones.
  struct { int scale; std::vector<int> notes; } cases[] = {
    { 1, { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 } },
    { 2, { 0, 2, 4, 5, 7, 9, 11 } },
    { 3, { 0, 2, 4, 7, 9 } },
  };
  for (const auto& c : cases) {
    std::vector<float> v = ShiftRegister(0.5f, 1.0f, false, c.scale, 200);
    for (float x : v) {
      float semitones = x * 96.0f;
      int note = static_cast<int>(lroundf(semitones));
      UT_ASSERT_FLOAT_EQ(semitones, static_cast<float>(note), 1e-3f);
      int in_octave = ((note % 12) + 12) % 12;
      bool in_scale = false;
      for (int n : c.notes) in_scale = in_scale || n == in_octave;
      UT_ASSERT_TRUE(in_scale);
    }
  }
  return 0;
}

UT_TEST(SteppedRandomLfoChangesOncePerCycle) {
  Random::Seed(7);
  Channel ch(MULTI_MODE_STAGES_ADVANCED);
  ch.ConfigureUnpatched(Config(segment::TYPE_TURING, true));
  ch.set_parameters(0, 0.5f, 0.0f);
  Outputs o = ch.Run(Seconds(10.0f));
  UT_ASSERT_TRUE(AllFinite(o));
  int changes = 0;
  for (size_t i = 1; i < o.size(); ++i) {
    if (o[i].value != o[i - 1].value) ++changes;
  }
  // ~2.04 Hz for 10 s.
  UT_ASSERT_TRUE(changes >= 18 && changes <= 22);
  UT_ASSERT_TRUE(MinValue(o) >= 0.0f && MaxValue(o) <= 1.0f);
  return 0;
}

UT_TEST(SmoothRandomLfoHasNoJumps) {
  Random::Seed(7);
  Channel ch(MULTI_MODE_STAGES_ADVANCED);
  ch.ConfigureUnpatched(Config(segment::TYPE_TURING, true));
  ch.set_parameters(0, 0.5f, 0.5f);
  ch.Run(Seconds(1.0f));
  Outputs o = ch.Run(Seconds(10.0f));
  UT_ASSERT_TRUE(AllFinite(o));
  float max_step = 0.0f;
  for (size_t i = 1; i < o.size(); ++i) {
    max_step = std::max(max_step, fabsf(o[i].value - o[i - 1].value));
  }
  UT_ASSERT_TRUE(max_step < 0.001f);
  UT_ASSERT_TRUE(MaxValue(o) - MinValue(o) > 0.1f);  // it does move
  return 0;
}

UT_TEST(BipolarRandomLfoStaysWithinFiveVolts) {
  Random::Seed(7);
  Channel ch(MULTI_MODE_STAGES_ADVANCED);
  ch.ConfigureUnpatched(Config(segment::TYPE_TURING, true, true));
  ch.set_parameters(0, 0.6f, 0.0f);
  Outputs o = ch.Run(Seconds(20.0f));
  UT_ASSERT_TRUE(MinValue(o) >= -kBipolarMax && MaxValue(o) <= kBipolarMax);
  UT_ASSERT_TRUE(MinValue(o) < -0.2f && MaxValue(o) > 0.2f);
  return 0;
}

UT_TEST(DoubleScrollStaysInRangeAndMoves) {
  // Unipolar 0..8 V; bipolar, like the other bipolar segments, -5..+5 V:
  // the same signal (same seed), centred on 0 V and scaled to +/-5/8.
  Outputs o[2];
  for (int bipolar = 0; bipolar < 2; ++bipolar) {
    Random::Seed(3);
    Channel ch(MULTI_MODE_STAGES_ADVANCED);
    ch.ConfigureUnpatched(Config(segment::TYPE_TURING, false, bipolar));
    ch.set_parameters(0, 0.7f, 0.5f);
    o[bipolar] = ch.Run(Seconds(30.0f));
    UT_ASSERT_TRUE(AllFinite(o[bipolar]));
    UT_ASSERT_TRUE(MaxValue(o[bipolar]) - MinValue(o[bipolar]) > 0.3f);
  }
  const Outputs& uni = o[0];
  const Outputs& bi = o[1];
  UT_ASSERT_TRUE(MinValue(uni) >= 0.0f && MaxValue(uni) <= 1.0f);
  UT_ASSERT_TRUE(MinValue(bi) >= -kBipolarMax - 1e-6f);
  UT_ASSERT_TRUE(MaxValue(bi) <= kBipolarMax + 1e-6f);
  for (size_t i = 0; i < uni.size(); ++i) {
    UT_ASSERT_FLOAT_EQ(bi[i].value, 2.0f * kBipolarMax * (uni[i].value - 0.5f),
                       1e-5f);
  }
  return 0;
}

// --- Groups ----------------------------------------------------------------

UT_TEST(GroupOfSegmentsMakesAnAdsr) {
  // Green, green, red looping, green with a gate in the first one: attack to
  // the top, decay to the red slider level, sustain while the gate is high,
  // release to 0 when it goes low.
  segment::Configuration adsr[4] = {
    Config(segment::TYPE_RAMP, false),
    Config(segment::TYPE_RAMP, false),
    Config(segment::TYPE_HOLD, true),
    Config(segment::TYPE_RAMP, false),
  };
  Channel ch(MULTI_MODE_STAGES);
  ch.ConfigurePatched(adsr, 4);
  ch.set_parameters(0, 0.3f, 0.5f);  // attack
  ch.set_parameters(1, 0.3f, 0.5f);  // decay
  ch.set_parameters(2, 0.4f, 0.5f);  // sustain level
  ch.set_parameters(3, 0.3f, 0.5f);  // release
  ch.Run(Seconds(0.1f));
  const size_t start = ch.now();
  ch.set_gate(Pulse(start, Seconds(2.0f)));
  Outputs o = ch.Run(Seconds(4.0f));

  UT_ASSERT_FLOAT_EQ(o[0].value, 0.0f, 0.01f);
  UT_ASSERT_TRUE(MaxValue(o) > 0.99f);
  UT_ASSERT_FLOAT_EQ(o[Seconds(1.5f)].value, 0.4f, 0.01f);  // sustain
  UT_ASSERT_TRUE(o[Seconds(2.0f) + 100].value < 0.4f);      // releasing
  UT_ASSERT_FLOAT_EQ(o[Seconds(3.9f)].value, 0.0f, 0.01f);
  return 0;
}

int main() {
  UT_RUN_TEST(LfoFrequencyFollowsSlider);
  UT_RUN_TEST(LfoFrequencyRanges);
  UT_RUN_TEST(AudioRangeOscillatorIsMiddleC);
  UT_RUN_TEST(UnipolarLfoSpansZeroToEightVolts);
  UT_RUN_TEST(BipolarLfoSwingsPlusMinusFiveVolts);
  UT_RUN_TEST(LfoPotFullyClockwiseIsSquare);
  UT_RUN_TEST(ClockedLfoFollowsClockWithDivisionAndMultiplication);
  UT_RUN_TEST(ResettableLfoRestartsOnEachTrigger);
  UT_RUN_TEST(DecayRestartsOnTriggerByDefault);
  UT_RUN_TEST(DecayWithoutRetriggerIgnoresTriggersUntilDone);
  UT_RUN_TEST(TimedPulseLastsLongerWithPotAndOutputsSliderLevel);
  UT_RUN_TEST(GateGeneratorPotSetsProbability);
  UT_RUN_TEST(SampleAndHoldOnlyChangesOnTrigger);
  UT_RUN_TEST(AdvancedLoopingStepAttenuatesInsteadOfSlewing);
  UT_RUN_TEST(SlewRiseTimeIsSetByPot);
  UT_RUN_TEST(SlewFallTimeIsSetBySlider);
  UT_RUN_TEST(UnipolarSlewRectifiesBipolarPassesNegative);
  UT_RUN_TEST(BasicModeLoneGreenOutputsZero);
  UT_RUN_TEST(BasicModeRandomSegmentsOutputZero);
  UT_RUN_TEST(ShiftRegisterLockedRepeatsEveryStepsClocks);
  UT_RUN_TEST(ShiftRegisterFullyUpInvertsEachPass);
  UT_RUN_TEST(ShiftRegisterStaysInRange);
  UT_RUN_TEST(QuantizedShiftRegisterPlaysNotesOfTheScale);
  UT_RUN_TEST(SteppedRandomLfoChangesOncePerCycle);
  UT_RUN_TEST(SmoothRandomLfoHasNoJumps);
  UT_RUN_TEST(BipolarRandomLfoStaysWithinFiveVolts);
  UT_RUN_TEST(DoubleScrollStaysInRangeAndMoves);
  UT_RUN_TEST(GroupOfSegmentsMakesAnAdsr);
  return UT_RESULT();
}
