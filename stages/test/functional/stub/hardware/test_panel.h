// The front and back panel of a test Stages module.
//
// The driver stand-ins in stub/hardware/stages/drivers/ read the controls
// and jacks from here and write the LEDs and DAC output here, so that the
// real firmware (stages.cc, ui.cc, chain_state.cc, cv_reader.cc, ...) runs
// unchanged while a test plays the user's part.

#ifndef STAGES_TEST_FUNCTIONAL_STUB_HARDWARE_TEST_PANEL_H_
#define STAGES_TEST_FUNCTIONAL_STUB_HARDWARE_TEST_PANEL_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

namespace test_hw {

const int kNumChannels = 6;
const size_t kSerialPacketSize = 24;

typedef std::array<uint8_t, kSerialPacketSize> SerialPacket;
typedef std::array<uint16_t, kNumChannels> DacFrame;

struct Panel {
  // Controls, as the user sets them. Sliders and pots go from 0 to 1; CV
  // inputs are in volts.
  float slider[kNumChannels];
  float pot[kNumChannels];
  float cv_volts[kNumChannels];
  bool button[kNumChannels];

  // Gate jacks: is a cable plugged in, and its level at a given sample.
  bool patched[kNumChannels];
  std::function<bool(uint32_t)> gate[kNumChannels];

  // The current sample, kept up to date by the test.
  uint32_t now;

  // What the module wrote: the 12 LEDs (6 above the buttons, then 6 in the
  // sliders) at the last LED refresh, and every DAC frame.
  uint32_t leds[2 * kNumChannels];
  std::vector<DacFrame> dac_output;

  // The two serial links to the neighbouring modules (0: left, 1: right).
  // Received packets wait in `rx`; transmitted ones go to `tx` (dropped when
  // nothing is connected).
  std::deque<SerialPacket> rx[2];
  std::function<void(const SerialPacket&)> tx[2];

  void Reset() {
    for (int i = 0; i < kNumChannels; ++i) {
      slider[i] = 0.0f;
      pot[i] = 0.0f;
      cv_volts[i] = 0.0f;
      button[i] = false;
      patched[i] = false;
      gate[i] = [](uint32_t) { return false; };
    }
    now = 0;
    for (int i = 0; i < 2 * kNumChannels; ++i) leds[i] = 0;
    dac_output.clear();
    for (int i = 0; i < 2; ++i) {
      rx[i].clear();
      tx[i] = nullptr;
    }
  }
};

inline Panel panel;

}  // namespace test_hw

#endif  // STAGES_TEST_FUNCTIONAL_STUB_HARDWARE_TEST_PANEL_H_
