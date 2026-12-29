// One run of uClock following a simulated external clock. timing.py runs it thousands of
// times to make the tables of the README. See test/README.md
//
// Everything is measured against the external clock without its jitter: tick n has to be
// played n * (beat / 96) after the first pulse.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
#include "uClock.h"

extern uint32_t timer_interval_us;
void uClockHandler();

static const int OUTPUT_PPQN = 96;
static const int STEP_TICKS = OUTPUT_PPQN / 4;
static const int BEATS = 200;
// where the clock ramps, jumps or stops
static const int CHANGE_BEAT = 48;
static const double FIRST_PULSE_US = 300123;
static const double STOP_US = 3e6;

struct Tick {
    uint32_t number;
    double time;
};

static uint64_t now_us = 1000;
static uint64_t next_tick_us = 0;
static bool new_interval_waits = false;
static std::vector<Tick> ticks;

uint32_t micros() { return (uint32_t)now_us; }
uint32_t millis() { return (uint32_t)(now_us / 1000); }

static void onTick(uint32_t tick)
{
    ticks.push_back({tick, (double)now_us});
}

static void runTimerUntil(uint64_t end)
{
    while (next_tick_us <= end) {
        now_us = next_tick_us;
        // the two kinds of hardware timers: a new interval is used by the tick that is
        // running (AVR, ESP32) or only by the one after it (Teensy, STM32, SAMD, RP2040)
        if (new_interval_waits) {
            next_tick_us += timer_interval_us;
            uClockHandler();
        } else {
            uClockHandler();
            next_tick_us += timer_interval_us;
        }
    }
    now_us = end;
}

int main(int argc, char **argv)
{
    if (argc != 13) {
        fprintf(stderr, "usage: timing <steady|ramp|jump|lost|stop|late|late_at> <strict> <input ppqn> "
            "<buffer> <bpm> <jitter us> <timer> <seed> <phase us> <set tempo> <first beat> <last beat>\n");
        return 1;
    }
    std::string scenario = argv[1];
    bool strict = atoi(argv[2]);
    int input_ppqn = atoi(argv[3]);
    int buffer = atoi(argv[4]);
    double bpm = atof(argv[5]);
    double jitter = atof(argv[6]);
    new_interval_waits = atoi(argv[7]);
    std::mt19937 random(atoi(argv[8]));
    std::uniform_real_distribution<double> delay(0, jitter);
    int phase = atoi(argv[9]);
    bool set_tempo = atoi(argv[10]);
    uint32_t first_tick = atoi(argv[11]) * OUTPUT_PPQN;
    uint32_t last_tick = atoi(argv[12]) * OUTPUT_PPQN;

    uClock.setInputPPQN((umodular::clock::uClockClass::PPQNResolution)input_ppqn);
    uClock.setOnOutputPPQN(onTick);
    if (strict)
        uClock.setStrictExternalMode(true);
    if (buffer > 0)
        uClock.setExtIntervalBuffer(buffer);
    uClock.init();
    if (set_tempo)
        uClock.setTempo(bpm);
    uClock.setClockMode(uClock.EXTERNAL_CLOCK);
    now_us = 100000;
    next_tick_us = (uint64_t)FIRST_PULSE_US + phase;
    uClock.start();

    // the external clock: where each pulse should be, and when it arrives
    int pulse_count = input_ppqn * BEATS;
    int change = input_ppqn * CHANGE_BEAT;
    std::vector<double> grid, arrival;
    std::vector<bool> lost;
    double time = FIRST_PULSE_US;
    for (int i = 0; i <= pulse_count; i++) {
        grid.push_back(time);
        arrival.push_back(time + delay(random));
        lost.push_back(scenario == "lost" && i > change && i % (input_ppqn * 4) == input_ppqn * 2 + 1);
        double tempo = bpm;
        if (scenario == "ramp")
            tempo += bpm * 0.5 * std::min(1.0, std::max(0.0, (i / (double)input_ppqn - CHANGE_BEAT) / 32));
        if (scenario == "jump" && i >= change)
            tempo *= 1.5;
        if (scenario == "stop" && i == change)
            time += STOP_US;
        time += 60e6 / tempo / input_ppqn;
    }

    double lowest_tempo = 1e9, highest_tempo = 0;
    for (int i = 0; i <= pulse_count; i++) {
        runTimerUntil((uint64_t)arrival[i]);
        if (scenario == "late_at")
            uClock.clockMeAt((uint32_t)grid[i]);
        else if (!lost[i])
            uClock.clockMe();
        if (i > input_ppqn * 8) {
            lowest_tempo = std::min(lowest_tempo, (double)uClock.getTempo());
            highest_tempo = std::max(highest_tempo, (double)uClock.getTempo());
        }
    }

    // the right time of a tick, -1 after the last pulse
    int ticks_per_pulse = OUTPUT_PPQN / input_ppqn;
    auto rightTime = [&](uint32_t tick) {
        size_t pulse = tick / ticks_per_pulse;
        if (pulse + 1 >= grid.size())
            return -1.0;
        double end = grid[pulse + 1];
        if (scenario == "stop" && (int)pulse == change)
            end = grid[pulse] + 60e6 / bpm / input_ppqn;
        return grid[pulse] + (end - grid[pulse]) * (tick % ticks_per_pulse) / ticks_per_pulse;
    };

    double worst_step = 0, worst_gap = 0, last_late_beat = -1, last_error = 0, last_time = 0;
    int alone = 0;
    for (size_t i = 1; i < ticks.size(); i++) {
        uint32_t tick = ticks[i].number;
        if (tick < first_tick)
            continue;
        if (tick > last_tick || rightTime(tick) < 0)
            break;
        double error = (ticks[i].time - rightTime(tick)) / 1000;
        if (tick % STEP_TICKS == 0) {
            worst_step = std::max(worst_step, fabs(error));
            last_error = error;
            last_time = ticks[i].time;
            if (fabs(error) > 5)
                last_late_beat = tick / (double)OUTPUT_PPQN;
        }
        if (tick == ticks[i - 1].number + 1) {
            double gap = (ticks[i].time - ticks[i - 1].time) - (rightTime(tick) - rightTime(tick - 1));
            worst_gap = std::max(worst_gap, fabs(gap) / 1000);
        }
        // played while the external clock was stopped
        if (scenario == "stop" && tick >= (uint32_t)(change + 1) * ticks_per_pulse
            && ticks[i].time < grid[change] + STOP_US - 1e5)
            alone++;
    }

    int lost_count = 0;
    for (int i = 0; i <= pulse_count; i++)
        lost_count += lost[i] && arrival[i] <= last_time;
    double pulses_late = lost_count > 0 ? last_error / lost_count / (60e3 / bpm / input_ppqn) : 0;
    printf("%.4f %.4f %.2f %.1f %.3f %.1f %.1f\n", worst_step, worst_gap, last_late_beat,
        alone / (double)STEP_TICKS, pulses_late, lowest_tempo, highest_tempo);
    return 0;
}
