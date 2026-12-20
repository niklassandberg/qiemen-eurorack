// Functional tests of chained Stages modules (README: "Multi-mode usage" and
// the Stages manual's "chaining modules").
//
// Two or three modules run the real firmware, each in its own process,
// connected by their serial links (chain.h). Each test is a script run by
// every module; `side` / `position` says which one is running it (0 is the
// leftmost). The scripts call Run() with the same durations on every module
// and only touch the panel and check the outputs of their own module.

#include <cmath>
#include <set>
#include <vector>

#include "stages/test/functional/chain.h"
#include "stages/test/unit/unit_test.h"

using namespace module_test;

namespace {

bool Near(float a, float b, float tolerance = 0.02f) {
  return fabsf(a - b) <= tolerance;
}

// A short press on one module's button; both modules run for the same time.
void Tap(Module* m, int side, int where, int ch) {
  if (side == where) m->Press(ch);
  m->Run(0.1f);
  if (side == where) m->Release(ch);
  m->Run(0.05f);
}

// Seven steps spread over two modules: the left module's first segment
// (red) is clocked, its five other segments and the right module's first
// two are yellow steps at 1, 2, ..., 7 V. A dummy cable on the right
// module's third input ends the group.
void StartSevenStepSequencer(int side, Module* m, MultiMode right_mode) {
  FactoryFlash(side == LEFT ? MULTI_MODE_STAGES : right_mode);
  if (side == LEFT) {
    m->Slider(0, 0.0f);
    m->Pot(0, 0.0f);
    for (int ch = 1; ch < kChannels; ++ch) m->Slider(ch, ch / 8.0f);
  } else {
    m->Slider(0, 6.0f / 8.0f);
    m->Slider(1, 7.0f / 8.0f);
    m->Slider(2, 0.0f);
    m->Patch(2, Module::Low());
  }
  m->Boot();
  m->Run(0.5f);
  // Segment types: every button press of the chain is seen by the last
  // module, which sends the change back to the module it belongs to.
  Tap(m, side, LEFT, 0);
  Tap(m, side, LEFT, 0);
  for (int ch = 1; ch < kChannels; ++ch) Tap(m, side, LEFT, ch);
  Tap(m, side, RIGHT, 0);
  Tap(m, side, RIGHT, 1);
  if (side == LEFT) m->Patch(0, Module::Low());
  m->Run(1.5f);  // past the save (and its LED blink)
}

// The left module's output level in each of `n` periods of a 4 Hz clock
// (sampled 3/4 through), and the right module's two first outputs.
struct Steps {
  std::vector<float> level;
  std::vector<Frame> frames;
};

Steps Clocked(int side, Module* m, int n) {
  if (side == LEFT) m->Patch(0, m->Clock(4.0f));
  Steps s;
  for (int i = 0; i < n; ++i) {
    Recording r = m->Run(0.25f);
    s.level.push_back(r.at(r.size() * 3 / 4, 0));
    s.frames.push_back(r.volts[r.size() * 3 / 4]);
  }
  if (side == LEFT) m->Patch(0, Module::Low());
  m->Run(0.1f);
  return s;
}

}  // namespace

// Two modules in the same mode find each other at power on and work as one
// module with twelve segments: a group started on the left module continues
// on the right one. The sequencer plays the right module's steps too, and
// the right module's outputs are the gates of its steps.
UT_TEST(ChainedModulesShareAGroup) {
  return RunChained(2, [](int side, Module* m) -> int {
    StartSevenStepSequencer(side, m, MULTI_MODE_STAGES);
    if (side == LEFT) {
      Recording r = m->Run(1.0f);
      UT_ASSERT_TRUE(r.LedFraction(kTypeLed[0], LED_COLOR_RED) > 0.9f);
      for (int ch = 1; ch < kChannels; ++ch) {
        UT_ASSERT_TRUE(r.LedFraction(kTypeLed[ch], LED_COLOR_YELLOW) > 0.9f);
      }
    } else {
      m->Run(1.0f);
    }

    Steps s = Clocked(side, m, 14);
    if (side == LEFT) {
      // Every step plays, in order, wrapping around after the 7th.
      std::set<int> heard;
      for (size_t i = 0; i < s.level.size(); ++i) {
        const float v = s.level[i];
        UT_ASSERT_TRUE(Near(v, roundf(v)));
        heard.insert(static_cast<int>(roundf(v)));
        if (i > 0) {
          const int previous = static_cast<int>(roundf(s.level[i - 1]));
          UT_ASSERT_EQ(static_cast<int>(roundf(v)), previous % 7 + 1);
        }
      }
      UT_ASSERT_EQ(heard.size(), 7u);
    } else {
      // 8 V on the right module's outputs while its steps play: twice each.
      int gate6 = 0;
      int gate7 = 0;
      for (const Frame& f : s.frames) {
        UT_ASSERT_TRUE(Near(f[0], 0.0f) || Near(f[0], 8.0f));
        UT_ASSERT_TRUE(Near(f[1], 0.0f) || Near(f[1], 8.0f));
        UT_ASSERT_TRUE(!(Near(f[0], 8.0f) && Near(f[1], 8.0f)));
        gate6 += Near(f[0], 8.0f);
        gate7 += Near(f[1], 8.0f);
      }
      UT_ASSERT_EQ(gate6, 2);
      UT_ASSERT_EQ(gate7, 2);
    }
    return 0;
  });
}

// Pressing a button on each module together makes a loop across the two
// modules: the sequencer then only plays from the left module's 5th step to
// the right module's 2nd.
UT_TEST(LoopAcrossTwoModules) {
  return RunChained(2, [](int side, Module* m) -> int {
    StartSevenStepSequencer(side, m, MULTI_MODE_STAGES);
    if (side == LEFT) m->Press(4); else m->Press(1);
    m->Run(0.2f);
    if (side == LEFT) m->Release(4); else m->Release(1);
    m->Run(1.5f);

    Steps s = Clocked(side, m, 12);
    if (side == LEFT) {
      std::set<int> heard;
      for (float v : s.level) heard.insert(static_cast<int>(roundf(v)));
      UT_ASSERT_TRUE(heard == std::set<int>({ 4, 5, 6, 7 }));
    }
    return 0;
  });
}

// Modules in different modes do not chain (README: segment generator and
// advanced segment generator do not chain with each other): the right
// module's first segment stays a single yellow step following its slider.
UT_TEST(DifferentModesDoNotChain) {
  return RunChained(2, [](int side, Module* m) -> int {
    StartSevenStepSequencer(side, m, MULTI_MODE_STAGES_ADVANCED);
    Steps s = Clocked(side, m, 10);
    if (side == LEFT) {
      std::set<int> heard;
      for (float v : s.level) heard.insert(static_cast<int>(roundf(v)));
      UT_ASSERT_TRUE(heard == std::set<int>({ 1, 2, 3, 4, 5 }));
    } else {
      for (const Frame& f : s.frames) {
        UT_ASSERT_TRUE(Near(f[0], 6.0f));
        UT_ASSERT_TRUE(Near(f[1], 7.0f));
      }
    }
    return 0;
  });
}

// Changing one module's mode updates the chain (README: "the LEDs will
// flash like on startup"): when the right module switches to the envelope
// mode, the left module plays its own five steps only.
UT_TEST(ModeChangeSplitsChain) {
  return RunChained(2, [](int side, Module* m) -> int {
    StartSevenStepSequencer(side, m, MULTI_MODE_STAGES);

    if (side == RIGHT) m->Press(3);
    m->Run(5.2f);
    if (side == RIGHT) m->Release(3);
    Recording r = m->Run(5.0f);
    if (side == LEFT) {
      // The start-up animation: a yellow LED runs across the module.
      UT_ASSERT_TRUE(r.LedFraction(kTypeLed[3], LED_COLOR_YELLOW) > 0.0f);
    } else {
      UT_ASSERT_EQ(FlashState().multimode, MULTI_MODE_SIX_IDENTICAL_EGS);
    }

    Steps s = Clocked(side, m, 10);
    if (side == LEFT) {
      std::set<int> heard;
      for (float v : s.level) heard.insert(static_cast<int>(roundf(v)));
      UT_ASSERT_TRUE(heard == std::set<int>({ 1, 2, 3, 4, 5 }));
    }
    return 0;
  });
}

// Three modules: the level (in steps of 0.5 V) of every step of a sequencer
// that starts on the first module. `modes` are the modules' modes, left to
// right. The first module's first segment is a clocked red; the yellow steps
// are all the other segments up to a dummy cable on the third module's third
// input, at 0.5, 1, 1.5, ... V in order.
int ThreeModuleSequencer(int position, Module* m, const MultiMode* modes,
                         std::set<int>* heard, std::vector<Frame>* frames) {
  FactoryFlash(modes[position]);
  m->Pot(0, 0.0f);
  for (int ch = 0; ch < kChannels; ++ch) {
    const int step = position * kChannels + ch;  // 0 is the clocked red
    m->Slider(ch, step / 16.0f);
  }
  if (position == 2) m->Patch(2, Module::Low());
  m->Boot();
  m->Run(0.5f);
  Tap(m, position, 0, 0);
  Tap(m, position, 0, 0);
  for (int p = 0; p < 3; ++p) {
    for (int ch = p == 0 ? 1 : 0; ch < (p == 2 ? 2 : kChannels); ++ch) {
      Tap(m, position, p, ch);
    }
  }
  if (position == 0) m->Patch(0, Module::Low());
  m->Run(1.5f);

  if (position == 0) m->Patch(0, m->Clock(4.0f));
  std::vector<int> order;
  for (int i = 0; i < 30; ++i) {
    Recording r = m->Run(0.25f);
    const Frame f = r.volts[r.size() * 3 / 4];
    frames->push_back(f);
    const float half_volts = 2.0f * f[0];
    UT_ASSERT_TRUE(position != 0 || Near(half_volts, roundf(half_volts)));
    order.push_back(static_cast<int>(roundf(half_volts)));
    heard->insert(order.back());
  }
  return 0;
}

// Three modules in the same mode make one chain of 18 segments: a sequencer
// started on the first module plays the steps of all three, in order, and
// the middle module's outputs are the gates of its steps.
UT_TEST(ThreeModulesShareAGroup) {
  return RunChained(3, [](int position, Module* m) -> int {
    const MultiMode modes[] = {
        MULTI_MODE_STAGES, MULTI_MODE_STAGES, MULTI_MODE_STAGES };
    std::set<int> heard;
    std::vector<Frame> frames;
    if (ThreeModuleSequencer(position, m, modes, &heard, &frames)) return 1;
    if (position == 0) {
      // 13 steps: the first module's 5, the second's 6, the third's 2.
      std::set<int> all;
      for (int i = 1; i <= 13; ++i) all.insert(i);
      UT_ASSERT_TRUE(heard == all);
      for (size_t i = 1; i < frames.size(); ++i) {
        const int previous = static_cast<int>(roundf(2.0f * frames[i - 1][0]));
        const int step = static_cast<int>(roundf(2.0f * frames[i][0]));
        UT_ASSERT_EQ(step, previous % 13 + 1);
      }
    } else if (position == 1) {
      // Each of its 6 steps plays at least twice in 30 clocks; one at a time.
      int gates[kChannels] = { 0 };
      for (const Frame& f : frames) {
        int high = 0;
        for (int ch = 0; ch < kChannels; ++ch) {
          UT_ASSERT_TRUE(Near(f[ch], 0.0f) || Near(f[ch], 8.0f));
          high += Near(f[ch], 8.0f);
          gates[ch] += Near(f[ch], 8.0f);
        }
        UT_ASSERT_TRUE(high <= 1);
      }
      for (int ch = 0; ch < kChannels; ++ch) UT_ASSERT_TRUE(gates[ch] >= 2);
    }
    return 0;
  });
}

// A module in another mode between two segment generators breaks the chain
// (README: modes 3-6 split a chain): the first module's sequencer only plays
// its own 5 steps, and the third module's segments stay single (a yellow
// step follows its slider).
UT_TEST(ModuleInAnotherModeSplitsChain) {
  return RunChained(3, [](int position, Module* m) -> int {
    const MultiMode modes[] = {
        MULTI_MODE_STAGES, MULTI_MODE_SIX_IDENTICAL_EGS, MULTI_MODE_STAGES };
    std::set<int> heard;
    std::vector<Frame> frames;
    if (ThreeModuleSequencer(position, m, modes, &heard, &frames)) return 1;
    if (position == 0) {
      UT_ASSERT_TRUE(heard == std::set<int>({ 1, 2, 3, 4, 5 }));
    } else if (position == 2) {
      for (const Frame& f : frames) {
        UT_ASSERT_TRUE(Near(f[0], 12.0f / 16.0f * 8.0f));
        UT_ASSERT_TRUE(Near(f[1], 13.0f / 16.0f * 8.0f));
      }
    }
    return 0;
  });
}

int main() {
  UT_RUN_TEST(ChainedModulesShareAGroup);
  UT_RUN_TEST(LoopAcrossTwoModules);
  UT_RUN_TEST(DifferentModesDoNotChain);
  UT_RUN_TEST(ModeChangeSplitsChain);
  UT_RUN_TEST(ThreeModulesShareAGroup);
  UT_RUN_TEST(ModuleInAnotherModeSplitsChain);
  return UT_RESULT();
}
