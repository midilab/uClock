// Firmware for the ESP32 emulator, see test/README.md
//
// the emulator runs on the time of your computer, so the numbers change a bit on each run
#include <uClock.h>

#define OUTPUT_PPQN 96
#define PULSES 120
#define PULSE_MS 20 // 24 PPQN at 125 bpm

volatile uint32_t ticks = 0;
volatile uint32_t steps = 0;
volatile uint32_t repeated = 0;
volatile uint32_t next_step = 0;

void onTick(uint32_t tick) {
  ticks = ticks + 1;
}

void onStep(uint32_t step) {
  if (step != next_step)
    repeated = repeated + 1;
  next_step = step + 1;
  steps = steps + 1;
}

void begin() {
  ticks = steps = repeated = next_step = 0;
  uClock.start();
}

void testInternal() {
  uClock.setTempo(120);
  begin();
  uint32_t start = micros();
  delay(3000);
  float bpm = ticks * 60e6 / OUTPUT_PPQN / (micros() - start);
  uClock.stop();
  Serial.printf("internal clock at 120 bpm: %.1f bpm\n", bpm);
}

// a tempo change on almost every tick: the timer can't stop
void testTempoChanges() {
  uint32_t stopped = 0;
  begin();
  for (int i = 0; i < 200; i++) {
    uint32_t before = ticks;
    uClock.setTempo(i % 2 ? 60 : 240);
    delay(15);
    if (ticks == before)
      stopped++;
  }
  uClock.stop();
  Serial.printf("200 tempo changes: clock stopped on %lu\n", (unsigned long)stopped);
}

void testExternal(const char *name, bool strict) {
  uClock.setStrictExternalMode(strict);
  uClock.setClockMode(uClock.EXTERNAL_CLOCK);
  begin();
  TickType_t last = xTaskGetTickCount();
  for (int i = 0; i < PULSES; i++) {
    uClock.clockMe();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(PULSE_MS));
  }
  uint32_t played = ticks;
  uClock.stop();
  Serial.printf("external clock, %s: ticks %lu of %d, steps %lu, out of order %lu\n", name,
                (unsigned long)played, PULSES * 4, (unsigned long)steps, (unsigned long)repeated);
}

void setup() {
  Serial.begin(115200);
  // called before init() on purpose
  uClock.setOutputPPQN(uClock.PPQN_96);
  uClock.setInputPPQN(uClock.PPQN_24);
  uClock.setOnOutputPPQN(onTick);
  uClock.setOnStep(onStep);
  uClock.init();
  testInternal();
  testTempoChanges();
  testExternal("non-strict", false);
  testExternal("strict", true);
  Serial.println("done");
}

void loop() {
}
