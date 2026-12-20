// Test stand-in for the STM32 peripheral library header. stages.cc only uses
// it to feed the watchdog.

#ifndef STM32F37X_CONF_H_
#define STM32F37X_CONF_H_

inline void IWDG_ReloadCounter() { }

#endif  // STM32F37X_CONF_H_
