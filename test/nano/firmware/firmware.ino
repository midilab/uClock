// Firmware for ../emulator.c, see test/README.md
//
// D2: external clock input, 24 PPQN
// D7: high for internal clock, low for external clock
// D8: changes on every output tick
// D9: changes on every step
// A0: goes high when the setup is done
//
// build with -DSTRICT for the strict external mode
#include <uClock.h>

void onOutputPPQN(uint32_t tick) {
  PINB = _BV(0);
}

void onStep(uint32_t step) {
  PINB = _BV(1);
}

void onPulse() {
  uClock.clockMe();
}

void setup() {
  pinMode(2, INPUT);
  pinMode(7, INPUT);
  pinMode(8, OUTPUT);
  pinMode(9, OUTPUT);

  uClock.setOnOutputPPQN(onOutputPPQN);
  uClock.setOnStep(onStep);
  uClock.init();
#ifdef STRICT
  uClock.setStrictExternalMode(true);
#endif
  if (digitalRead(7)) {
    uClock.setTempo(126);
  } else {
    uClock.setClockMode(uClock.EXTERNAL_CLOCK);
    attachInterrupt(digitalPinToInterrupt(2), onPulse, RISING);
  }
  uClock.start();

  pinMode(A0, OUTPUT);
  digitalWrite(A0, HIGH);
}

void loop() {
}
