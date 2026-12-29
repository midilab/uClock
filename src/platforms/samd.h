#include <Arduino.h>

// 24 bits timer
#include <TimerTCC0.h>
// uses TimerTcc0
// 16 bits timer
//#include <TimerTC3.h>
// uses TimerTc3
// restores the previous state, so it can be nested or used inside an ISR
#define ATOMIC(X) { uint32_t _uclock_primask = __get_PRIMASK(); __disable_irq(); X; __set_PRIMASK(_uclock_primask); }

// forward declaration of ISR
void uClockHandler();

void initTimer(uint32_t init_clock)
{
    TimerTcc0.initialize(init_clock);

    // attach to generic uclock ISR
    TimerTcc0.attachInterrupt(uClockHandler);
}

void setTimer(uint32_t us_interval)
{
    // not running yet
    if (!TCC0->CTRLA.bit.ENABLE) {
        TimerTcc0.setPeriod(us_interval);
        return;
    }

    // the prescaler can't change while running, the slowest tick is 349ms
    uint32_t cycles = us_interval * (CPU_HZ / 1000000);
    if (cycles > RESOLUTION)
        cycles = RESOLUTION;

    // use the period buffer: the running tick ends as it is, the next one takes the
    // new interval. setPeriod() changes the running tick, and if it is already past the
    // new period the timer has to count all its 24 bits before the next one
    TCC0->PERB.reg = cycles;
    while (TCC0->SYNCBUSY.bit.PERB);
}
