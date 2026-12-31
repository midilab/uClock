// Firmware for the STM32F103 emulator, see test/README.md
#include <uClock.h>

#define OUTPUT_PPQN 96
#define PULSE_US 20833 // 24 PPQN at 120 bpm
#define CHANGE_US 23170
// ticks not checked: the first 4 pulses, uClock waits for each one until it knows the tempo
#define SYNC_TICKS 20

volatile uint32_t ticks = 0;
volatile uint32_t early = 0;
volatile uint32_t late = 0;
volatile uint32_t last_tick_us = 0;
uint32_t shortest_us = 0;
uint32_t longest_us = 0;

void onTick(uint32_t tick) {
  uint32_t now = micros();
  uint32_t interval = now - last_tick_us;
  last_tick_us = now;
  ticks = ticks + 1;
  if (ticks > SYNC_TICKS && interval < shortest_us)
    early = early + 1;
  if (ticks > SYNC_TICKS && interval > longest_us)
    late = late + 1;
}

void begin(uint32_t shortest, uint32_t longest) {
  shortest_us = shortest;
  longest_us = longest;
  ticks = early = late = 0;
  last_tick_us = micros();
}

void report(const char *name, uint32_t expected) {
  Serial1.print(name);
  Serial1.print(": ticks ");
  Serial1.print(ticks);
  Serial1.print(" of ");
  Serial1.print(expected);
  Serial1.print(", too early ");
  Serial1.print(early);
  Serial1.print(", too late ");
  Serial1.println(late);
}

// the tempo goes up and down between 145 and 160 bpm
void testTempoChanges() {
  float bpm = 145;
  float change = 0.5;
  float expected = 0;
  uClock.setTempo(bpm);
  uClock.start();
  begin(60e6 / OUTPUT_PPQN / 160 * 0.7, 60e6 / OUTPUT_PPQN / 145 * 1.1);
  uint32_t last = micros();
  for (uint8_t i = 0; i < 64; ) {
    if (micros() - last < CHANGE_US)
      continue;
    last += CHANGE_US;
    i++;
    expected += bpm * OUTPUT_PPQN / 60e6 * CHANGE_US;
    bpm += change;
    if (bpm >= 160 || bpm <= 145)
      change = -change;
    uClock.setTempo(bpm);
  }
  uClock.stop();
  report("tempo changes", expected + 0.5);
}

void testExternal(const char *name, bool strict) {
  const uint32_t pulses = 72;
  uClock.setStrictExternalMode(strict);
  uClock.setClockMode(uClock.EXTERNAL_CLOCK);
  uClock.start();
  begin(PULSE_US / 4 * 0.7, PULSE_US / 4 * 1.3);
  uint32_t last = micros();
  for (uint32_t i = 0; i < pulses; ) {
    if (micros() - last < PULSE_US)
      continue;
    last += PULSE_US;
    uClock.clockMe();
    i++;
  }
  delay(PULSE_US / 1000);
  uClock.stop();
  report(name, pulses * 4);
}

void setup() {
  Serial1.begin(115200);
  uClock.setOnOutputPPQN(onTick);
  uClock.init();
  testTempoChanges();
  testExternal("external clock, non-strict", false);
  testExternal("external clock, strict", true);
  Serial1.println("done");
}

void loop() {
}
