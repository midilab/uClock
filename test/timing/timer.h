// Takes the place of src/platforms/software.h on the simulation: a timer that is always on
// time, as the hardware ones are. See timing.cpp
#include <Arduino.h>

#define ATOMIC(X) { X; }

void uClockHandler();

uint32_t timer_interval_us = 0;

void initTimer(uint32_t us_interval) { timer_interval_us = us_interval; }
void setTimer(uint32_t us_interval) { timer_interval_us = us_interval; }

void softwareTimerHandler(uint32_t) {}
void softwareTimerRestart(uint32_t) {}
void softwareTimerSetTickDue(uint32_t) {}
uint32_t softwareTimerTickDueMicros() { return micros(); }
