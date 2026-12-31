// Uses all the features of uClock, only to check that they compile on each board.
// See test/README.md
#include <uClock.h>

#define TRACKS 4

const int8_t shuffle[] = {0, 12, -3, 5};
volatile uint32_t result = 0;

void onTick(uint32_t tick) {
  result += tick;
}

void onStep(uint32_t step, uint8_t track) {
  result += step + uClock.getShuffleLength(track) + uClock.getShuffleOffset(step, track);
}

void onEvent() {
  result += uClock.getTickDueMicros();
}

void setup() {
  // everything set before init()
  uClock.setOutputPPQN(uClock.PPQN_480);
  uClock.setInputPPQN(uClock.PPQN_24);
  uClock.setOnOutputPPQN(onTick);
  uClock.setOnOutputPPQNEnd(onTick);
  uClock.setOnStep(onStep, TRACKS);
  uClock.setOnSync(uClock.PPQN_1, onTick);
  uClock.setOnSync(uClock.PPQN_24, onTick);
  uClock.setOnClockStart(onEvent);
  uClock.setOnClockStop(onEvent);
  uClock.setOnClockPause(onEvent);
  uClock.setOnClockContinue(onEvent);
  uClock.setTempo(126);
  uClock.setStrictExternalMode(true);
  uClock.setExtIntervalBuffer(24);
  uClock.setPhaseLockQuartersCount(1);
  for (uint8_t track = 0; track < TRACKS; track++) {
    uClock.setShuffleTemplate(shuffle, 4, track);
    uClock.setShuffleData(1, 7, track);
    uClock.setShuffle(true, track);
  }
  uClock.init();
  uClock.start();
}

void loop() {
  uClock.run();
  uClock.syncInternalClockToBeat(micros());
  uClock.pause();
  uClock.setOutputPPQN(uClock.PPQN_96);
  uClock.setInputPPQN(uClock.PPQN_4);
  uClock.resetCountersToPosition(96);
  uClock.resetPosition();
  uClock.setClockMode(uClock.EXTERNAL_CLOCK);
  uClock.clockMe();
  uClock.clockMeAt(micros());
  uClock.tap();
  result += uClock.getTempo() + uClock.getInternalPhaseCorrectionUs() + uClock.getInternalPhaseSlewTicksRemaining();
  result += uClock.getExternalTicksRemaining() + uClock.getLastAcceptedExternalInterval() + uClock.getExternalClockPulseAge();
  result += uClock.isExternalClockStalled() + uClock.isStrictExternalMode() + uClock.isShuffled(0);
  uClock.setClockMode(uClock.INTERNAL_CLOCK);
  uClock.stop();
}
