// Test stand-in for stages/drivers/cv_adc.h. The CV inputs are set in volts
// on the test panel. The input stage is inverting, which the default
// calibration (adc_scale = -1, 1.0 = 8 V) undoes, so the raw reading is
// -volts / 8.

#ifndef STAGES_DRIVERS_CV_ADC_H_
#define STAGES_DRIVERS_CV_ADC_H_

#include "stmlib/stmlib.h"

#include "test_panel.h"

namespace stages {

const int kNumCvAdcChannels = 6;

class CvAdc {
 public:
  CvAdc() { }
  ~CvAdc() { }

  void Init() { }
  void DeInit() { }
  void Convert() { }

  inline int16_t value(int channel) const {
    float x = -test_hw::panel.cv_volts[channel] / 8.0f * 32768.0f;
    if (x < -32768.0f) x = -32768.0f;
    if (x > 32767.0f) x = 32767.0f;
    return static_cast<int16_t>(x);
  }

  inline float float_value(int channel) const {
    return static_cast<float>(value(channel)) / 32768.0f;
  }

 private:
  DISALLOW_COPY_AND_ASSIGN(CvAdc);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_CV_ADC_H_
