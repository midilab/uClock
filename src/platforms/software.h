#include <Arduino.h>

/*
    Generic fallback approach that doesn't rely on any particular MCU's interrupts or RTOS threads etc.
    Checks the time it's given against when the next tick is due.
    requires calling softwareTimerHandler(micros()); inside loop() in order to trigger tick processing
    (uClock.run() does this). function signature: void softwareTimerHandler(uint32_t micros_time);

    Ticks keep time even when the loop is late: each tick is due one interval after the last one
    was due, not after it actually ran, and a late call fires every tick that has come due.
    uClock.getTickDueMicros() says when the tick being handled was due, so a host can schedule its
    output for that moment (for example with MIDI timestamps). Passing a time ahead of micros(),
    as uClock.run(micros() + lookahead) does, works ticks out early for that kind of scheduling.

    @author     Doctea
*/

#define ATOMIC(X) X;

// The most ticks one call will fire to catch up. Further behind than this (the host stalled, or
// slept) it starts again from now rather than firing a long burst of old ticks.
#ifndef UCLOCK_SOFTWARE_MAX_CATCH_UP
    #define UCLOCK_SOFTWARE_MAX_CATCH_UP 64
#endif

// forward declaration of ISR
void uClockHandler();

uint32_t uclock_last_time_ticked;    // when the last tick was due
uint32_t uclock_us_interval;
uint32_t uclock_tick_due_us;         // when the tick being handled now was due

// call this as often as possible to tick the uClock
void softwareTimerHandler(uint32_t micros_time) {
    if (uclock_us_interval == 0)
        return;
    uint16_t fired = 0;
    while ((int32_t)(micros_time - uclock_last_time_ticked) >= (int32_t)uclock_us_interval) {
        if (fired >= UCLOCK_SOFTWARE_MAX_CATCH_UP) {
            uclock_last_time_ticked = micros_time;
            return;
        }
        uclock_last_time_ticked += uclock_us_interval;
        uclock_tick_due_us = uclock_last_time_ticked;
        uClockHandler();
        fired++;
    }
}

// Start counting from this time: uClock.start() calls it, so ticks that came due before the
// clock started (while the host was still setting up, say) don't all fire at once.
void softwareTimerRestart(uint32_t micros_time) {
    uclock_last_time_ticked = micros_time;
    uclock_tick_due_us = micros_time;
}

uint32_t softwareTimerTickDueMicros() {
    return uclock_tick_due_us;
}

// for the ticks played by a pulse of the external clock, not by the timer
void softwareTimerSetTickDue(uint32_t micros_time) {
    uclock_tick_due_us = micros_time;
}

void initTimer(uint32_t init_clock)
{
    // nothing to set up: just start counting from now
    uclock_last_time_ticked = micros();
    uclock_tick_due_us = uclock_last_time_ticked;
    uclock_us_interval = init_clock;
}

void setTimer(uint32_t us_interval)
{
    uclock_us_interval = us_interval;
}
