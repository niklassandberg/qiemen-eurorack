// Test stand-in for stages/drivers/switches.h. The debouncing is the real
// one (a button counts as pressed after 8 consecutive 1 ms reads); only the
// GPIO read is replaced by the test panel's buttons.

#ifndef STAGES_DRIVERS_SWITCHES_H_
#define STAGES_DRIVERS_SWITCHES_H_

#include "stmlib/stmlib.h"

#include "test_panel.h"

namespace stages {

const int kNumSwitches = 6;

class Switches {
 public:
  Switches() { }
  ~Switches() { }

  void Init() {
    for (int i = 0; i < kNumSwitches; ++i) switch_state_[i] = 0xff;
  }

  void Debounce() {
    for (int i = 0; i < kNumSwitches; ++i) {
      // The pins are pulled up: a pressed button reads 0.
      switch_state_[i] = (switch_state_[i] << 1) | !test_hw::panel.button[i];
    }
  }

  inline bool released(int channel) const {
    return switch_state_[channel] == 0x7f;
  }

  inline bool just_pressed(int channel) const {
    return switch_state_[channel] == 0x80;
  }

  inline bool pressed(int channel) const {
    return switch_state_[channel] == 0x00;
  }

  inline bool pressed_immediate(int channel) const {
    return (channel == 0 || channel == 5) && test_hw::panel.button[channel];
  }

 private:
  uint8_t switch_state_[kNumSwitches];

  DISALLOW_COPY_AND_ASSIGN(Switches);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_SWITCHES_H_
