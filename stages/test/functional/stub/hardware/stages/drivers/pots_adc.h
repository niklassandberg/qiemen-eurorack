// Test stand-in for stages/drivers/pots_adc.h. It scans the pots and sliders
// through the same 8-address multiplexer sequence as the real driver (one
// pot and one slider every other Convert() call), so the firmware sees the
// panel with the same delays as on the module.

#ifndef STAGES_DRIVERS_POTS_ADC_H_
#define STAGES_DRIVERS_POTS_ADC_H_

#include "stmlib/stmlib.h"

#include "test_panel.h"

namespace stages {

const int kNumAdcChannels = 6;
const int kNumMuxAddresses = 8;

enum AdcGroup {
  ADC_GROUP_POT,
  ADC_GROUP_SLIDER = kNumAdcChannels,
};

class PotsAdc {
 public:
  PotsAdc() { }
  ~PotsAdc() { }

  void Init() {
    for (int i = 0; i < ADC_GROUP_SLIDER + kNumAdcChannels; ++i) {
      values_[i] = 0;
    }
    mux_address_ = 0;
    conversion_done_ = true;
    pot_index_ = 0xff;
    slider_index_ = 0xff;
  }

  void DeInit() { }

  void Convert() {
    // Same mux tables as the real (non-flipped) driver.
    static const uint8_t pot_index[kNumMuxAddresses] = {
      0xff, 2, 4, 1, 3, 0, 0xff, 5 };
    static const uint8_t slider_index[kNumMuxAddresses] = {
      3, 2, 1, 4, 0, 0xff, 5, 0xff };
    if (conversion_done_) {
      pot_index_ = pot_index[mux_address_];
      if (pot_index_ != 0xff) {
        values_[ADC_GROUP_POT + pot_index_] =
            ToAdc(test_hw::panel.pot[pot_index_]);
      }
      slider_index_ = slider_index[mux_address_];
      if (slider_index_ != 0xff) {
        values_[ADC_GROUP_SLIDER + slider_index_] =
            ToAdc(test_hw::panel.slider[slider_index_]);
      }
      mux_address_ = (mux_address_ + 1) % kNumMuxAddresses;
    }
    conversion_done_ = !conversion_done_;
  }

  inline int32_t value(AdcGroup group, int channel) const {
    return static_cast<int32_t>(values_[channel + group]);
  }

  inline float float_value(AdcGroup group, int channel) const {
    return static_cast<float>(value(group, channel)) / 65536.0f;
  }

  inline uint8_t pot_index() const {
    return pot_index_;
  }

  inline uint8_t slider_index() const {
    return slider_index_;
  }

 private:
  static uint16_t ToAdc(float x) {
    if (x < 0.0f) x = 0.0f;
    if (x > 1.0f) x = 1.0f;
    return static_cast<uint16_t>(x * 65535.0f);
  }

  uint16_t values_[ADC_GROUP_SLIDER + kNumAdcChannels];
  int mux_address_;
  bool conversion_done_;
  uint8_t pot_index_;
  uint8_t slider_index_;

  DISALLOW_COPY_AND_ASSIGN(PotsAdc);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_POTS_ADC_H_
