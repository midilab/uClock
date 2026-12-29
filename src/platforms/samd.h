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

// interval waiting for the next tick
static volatile uint32_t next_interval = 0;

void uClockTimerISR()
{
    // the counter has just restarted, the only safe time to change its period: if it is
    // already past the new period, it has to count all its 24 bits before the next tick.
    // PERB register doesn't help, it is not buffered at the timer mode TimerTcc0 uses
    uint32_t interval = next_interval;
    if (interval > 0) {
        next_interval = 0;
        TimerTcc0.setPeriod(interval);
    }
    uClockHandler();
}

void initTimer(uint32_t init_clock)
{
    TimerTcc0.initialize(init_clock);

    // attach to generic uclock ISR
    TimerTcc0.attachInterrupt(uClockTimerISR);
}

void setTimer(uint32_t us_interval)
{
    // the prescaler can't change while running, 24 bits at 48MHz is the slowest tick
    next_interval = us_interval < 349525 ? us_interval : 349525;
}
