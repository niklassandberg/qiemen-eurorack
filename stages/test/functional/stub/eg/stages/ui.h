// Test stand-in for stages/ui.h.
//
// The real Ui reads the buttons and drives the LEDs through the STM32's GPIO
// pins. The envelope modes only use set_led(), set_slider_led() and
// switches().pressed(), so this version records the LEDs and lets the test
// press buttons. Everything else the envelope code sees (Settings, Envelope,
// EnvelopeManager, EnvelopeMode, LedColor) is the real firmware code.

#ifndef STAGES_UI_H_
#define STAGES_UI_H_

// The real ui.h reaches <cmath>, `using namespace std` and kSampleRate
// (segment_generator.h) through stages/cv_reader.h -> chain_state.h. Keep
// them so that the firmware code compiles exactly as on the module (e.g.
// abs() of a float in envelope_mode.cc is std::abs).
#include <cmath>

#include "stmlib/stmlib.h"

#include "stages/drivers/leds.h"
#include "stages/io_buffer.h"
#include "stages/segment_generator.h"
#include "stages/settings.h"

namespace stages {

using namespace std;

class Switches {
 public:
  Switches() { Release(); }

  inline bool pressed(int channel) const { return pressed_[channel]; }

  void set_pressed(int channel, bool pressed) { pressed_[channel] = pressed; }
  void Release() {
    for (size_t i = 0; i < kNumChannels; ++i) pressed_[i] = false;
  }

 private:
  bool pressed_[kNumChannels];
};

class Ui {
 public:
  Ui() {
    for (size_t i = 0; i < kNumChannels; ++i) {
      led_color_[i] = LED_COLOR_OFF;
      slider_led_[i] = false;
    }
  }

  void set_led(int i, LedColor color) {
    led_color_[i] = color;
  }

  void set_slider_led(int i, bool value, int duration) {
    slider_led_[i] = value;
  }

  inline const Switches& switches() const { return switches_; }

  // Test helpers.
  Switches* mutable_switches() { return &switches_; }
  LedColor led(int i) const { return led_color_[i]; }
  bool slider_led(int i) const { return slider_led_[i]; }

 private:
  Switches switches_;
  LedColor led_color_[kNumChannels];
  bool slider_led_[kNumChannels];
};

}  // namespace stages

#endif  // STAGES_UI_H_
