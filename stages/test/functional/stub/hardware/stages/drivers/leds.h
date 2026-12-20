// Test stand-in for stages/drivers/leds.h: Write() puts the colors on the
// test panel instead of the LED driver chips.

#ifndef STAGES_DRIVERS_LEDS_H_
#define STAGES_DRIVERS_LEDS_H_

#include "stmlib/stmlib.h"

#include "test_panel.h"

namespace stages {

const int kNumLEDs = 6;

enum LedGroup {
  LED_GROUP_UI,
  LED_GROUP_SLIDER = kNumLEDs,
};

enum LedColor {
  LED_COLOR_OFF = 0,
  LED_COLOR_RED = 0xff0000,
  LED_COLOR_GREEN = 0x00ff00,
  LED_COLOR_YELLOW = 0xffff00,
};

class Leds {
 public:
  Leds() { }
  ~Leds() { }

  void Init() { Clear(); }
  void Write() {
    for (int i = 0; i < LED_GROUP_SLIDER + kNumLEDs; ++i) {
      test_hw::panel.leds[i] = colors_[i];
    }
  }
  void Clear() {
    for (int i = 0; i < LED_GROUP_SLIDER + kNumLEDs; ++i) colors_[i] = 0;
  }

  void set(int index, uint32_t color) {
    colors_[index] = color;
  }

 private:
  uint32_t colors_[LED_GROUP_SLIDER + kNumLEDs];

  DISALLOW_COPY_AND_ASSIGN(Leds);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_LEDS_H_
