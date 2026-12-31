#include <Arduino.h>

#if !defined(STM32_CORE_VERSION) || (STM32_CORE_VERSION  < 0x01090000)
  #error "Due to API change, this library is compatible with STM32_CORE_VERSION >= 0x01090000. Please update/install stm32duino core."
#endif

#if defined(TIM1)
  TIM_TypeDef * TimerInstance = TIM1;
#else
  TIM_TypeDef * TimerInstance = TIM2;
#endif

// instantiate HardwareTimer object
HardwareTimer * _uclockTimer = new HardwareTimer(TimerInstance);

// restores the previous state, so it can be nested or used inside an ISR
#define ATOMIC(X) { uint32_t _uclock_primask = __get_PRIMASK(); __disable_irq(); X; __set_PRIMASK(_uclock_primask); }

// forward declaration of ISR
void uClockHandler();

void initTimer(uint32_t us_interval)
{
  _uclockTimer->setOverflow(us_interval, MICROSEC_FORMAT);
  // load the first interval now, before the interrupt is attached
  _uclockTimer->refresh();
  _uclockTimer->attachInterrupt(uClockHandler);
  _uclockTimer->resume();
}

void setTimer(uint32_t us_interval)
{
  // buffered by the timer: the running tick ends as it is, the next one takes the
  // new interval. Don't refresh() here, it restarts the tick and fires an extra one
  _uclockTimer->setOverflow(us_interval, MICROSEC_FORMAT);
}

