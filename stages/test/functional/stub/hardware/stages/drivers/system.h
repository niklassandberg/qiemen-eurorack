// Test stand-in for stages/drivers/system.h: there are no clocks, timers or
// interrupts to set up; the test calls SysTick_Handler() and Dac::Fill()
// itself at the right rates.

#ifndef STAGES_DRIVERS_SYSTEM_H_
#define STAGES_DRIVERS_SYSTEM_H_

#include "stmlib/stmlib.h"

namespace stages {

class System {
 public:
  System() { }
  ~System() { }

  void Init(bool application) { }
  void StartTimers() { }

 private:
  DISALLOW_COPY_AND_ASSIGN(System);
};

}  // namespace stages

#endif  // STAGES_DRIVERS_SYSTEM_H_
