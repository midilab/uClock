#include <vector>

#include <unity.h>

#include "uClock.h"

extern uint32_t uclock_us_interval;
extern uint32_t uclock_tick_due_us;

static uint32_t fake_micros = 0;
static umodular::clock::uClockClass *callback_clock = nullptr;
static std::vector<uint32_t> fired_steps;
static std::vector<uint32_t> fired_ticks;
static std::vector<int16_t> shuffle_lengths;
static std::vector<uint32_t> sync_24_ticks;
static uint32_t sync_24_count = 0;
static uint32_t sync_4_count = 0;
static bool request_reentrant_tick = false;
static std::vector<uint8_t> callback_order;

uint32_t micros()
{
    return fake_micros;
}

uint32_t millis()
{
    return fake_micros / 1000;
}

static void record_step(uint32_t step)
{
    // the global uClock keeps this callback after its test
    if (callback_clock == nullptr)
        return;
    fired_steps.push_back(step);
    uint32_t callback_tick = callback_clock->tick;
    fired_ticks.push_back(callback_tick);
    shuffle_lengths.push_back(callback_clock->getShuffleLength());
}

static uint32_t replaced_step_count = 0;
static void record_step_replaced(uint32_t)
{
    ++replaced_step_count;
}

static void record_sync_24(uint32_t tick)
{
    sync_24_ticks.push_back(tick);
    ++sync_24_count;
    if (request_reentrant_tick) {
        request_reentrant_tick = false;
        callback_clock->handleInternalClock();
    }
}

static void record_sync_4(uint32_t)
{
    ++sync_4_count;
}

static void record_order_sync(uint32_t)
{
    callback_order.push_back(1);
}

static void record_order_step(uint32_t)
{
    callback_order.push_back(2);
}

static void record_order_end(uint32_t)
{
    callback_order.push_back(3);
}

// the timer always tells when the tick was due
static void timer_tick(umodular::clock::uClockClass &clock)
{
    uclock_tick_due_us = fake_micros;
    clock.handleInternalClock();
}

static void run_until_tick(umodular::clock::uClockClass &clock, uint32_t end_tick)
{
    while (clock.tick < end_tick) {
        fake_micros += 1000;
        clock.handleInternalClock();
    }
}

void setUp()
{
    fake_micros = 0;
    callback_clock = nullptr;
    fired_steps.clear();
    fired_ticks.clear();
    shuffle_lengths.clear();
    sync_24_ticks.clear();
    sync_24_count = 0;
    sync_4_count = 0;
    request_reentrant_tick = false;
    callback_order.clear();
    replaced_step_count = 0;
}

void tearDown()
{
}

static void test_sync_callback_growth_preserves_existing_entries()
{
    umodular::clock::uClockClass clock;
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_4, record_sync_4);
    clock.init();

    TEST_ASSERT_EQUAL_UINT8(2, clock.sync_callback_size);
    TEST_ASSERT_EQUAL_UINT16(4, clock.sync_callbacks[0].sync_ref);
    TEST_ASSERT_EQUAL_UINT16(24, clock.sync_callbacks[1].sync_ref);

    clock.setOnSync(umodular::clock::uClockClass::PPQN_1, record_sync_4);
    TEST_ASSERT_EQUAL_UINT8(3, clock.sync_callback_size);

    clock.clock_state = umodular::clock::uClockClass::STARTED;
    run_until_tick(clock, 8);

    TEST_ASSERT_EQUAL_UINT32(2, sync_24_count);
    TEST_ASSERT_EQUAL_UINT32(2, sync_4_count); // PPQN_4 and the late PPQN_1
}

// ─── default (non-strict) external sync ───────────────────────────────────────
// Pulses and timer ticks are played in time order, the timer period being the one uClock set.

static uint32_t ext_next_tick_us = 0;
static uint32_t ext_next_pulse_us = 0;
static std::vector<uint32_t> ext_pulse_times;
static std::vector<uint32_t> ext_step_times;

static void record_ext_step(uint32_t step)
{
    fired_steps.push_back(step);
    ext_step_times.push_back(fake_micros);
}

static void start_external(umodular::clock::uClockClass &clock, size_t buffer_size)
{
    ext_pulse_times.clear();
    ext_step_times.clear();
    clock.setExtIntervalBuffer(buffer_size);
    clock.setOnStep(record_ext_step);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.init();
    fake_micros = 1000;
    clock.start();
    ext_next_tick_us = fake_micros + uclock_us_interval;
    ext_next_pulse_us = 50000;
}

static void play_until(umodular::clock::uClockClass &clock, uint32_t end_us)
{
    while (ext_next_tick_us < end_us) {
        fake_micros = ext_next_tick_us;
        ext_next_tick_us += uclock_us_interval;
        clock.handleInternalClock();
    }
}

static void play_pulses(umodular::clock::uClockClass &clock, uint32_t count, uint32_t interval_us)
{
    for (uint32_t i = 0; i < count; i++) {
        play_until(clock, ext_next_pulse_us);
        fake_micros = ext_next_pulse_us;
        ext_pulse_times.push_back(fake_micros);
        clock.clockMe();
        ext_next_pulse_us += interval_us;
    }
}

static void assert_steps_in_order()
{
    for (size_t i = 0; i < fired_steps.size(); i++)
        TEST_ASSERT_EQUAL_UINT32(i, fired_steps[i]);
}

// at 24 PPQN input step n belongs to pulse 6 * n
static void assert_steps_in_phase(size_t first)
{
    for (size_t i = first; i < ext_step_times.size(); i++) {
        size_t pulse = fired_steps[i] * 6;
        if (pulse < ext_pulse_times.size())
            TEST_ASSERT_UINT32_WITHIN(1000, ext_pulse_times[pulse], ext_step_times[i]);
    }
}

static void test_default_external_sync_plays_each_step_once_and_in_phase()
{
    const uint32_t intervals[] = {41667, 20833, 14368}; // 60, 120, 174 bpm
    for (uint32_t interval : intervals) {
        setUp();
        umodular::clock::uClockClass clock;
        start_external(clock, 1);
        play_pulses(clock, 24 * 12, interval);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(47, fired_steps.size());
        assert_steps_in_order();
        assert_steps_in_phase(24);
    }
}

static void test_default_external_sync_does_not_depend_on_display_buffer()
{
    umodular::clock::uClockClass clock;
    start_external(clock, 32);
    play_pulses(clock, 24 * 8, 20833);
    play_pulses(clock, 24 * 4, 27778);
    assert_steps_in_order();
    // two quarters after the tempo change it must be back in phase
    assert_steps_in_phase(40);
}

static void test_default_external_sync_does_not_retrigger_when_clock_stops_on_a_beat()
{
    umodular::clock::uClockClass clock;
    start_external(clock, 1);
    play_pulses(clock, 24 * 4 + 1, 20833);
    play_until(clock, fake_micros + 2000000);
    assert_steps_in_order();
}

// the external clock is slower than the tempo uClock had before: it can't play ahead of the
// pulses, going back to fix it plays the same steps again
static void test_default_external_sync_never_repeats_a_step_at_start()
{
    using Clock = umodular::clock::uClockClass;
    for (float own_tempo : {60.0f, 126.0f, 174.0f, 300.0f}) {
        for (uint32_t bpm : {40u, 60u, 70u, 90u, 126u, 200u}) {
            for (uint32_t phase : {100u, 1500u, 3300u}) {
                setUp();
                Clock clock;
                ext_step_times.clear();
                ext_pulse_times.clear();
                clock.setOnStep(record_ext_step);
                clock.init();
                clock.setTempo(own_tempo);
                clock.setClockMode(Clock::EXTERNAL_CLOCK);
                fake_micros = 1000;
                clock.start();
                ext_next_pulse_us = 50000;
                ext_next_tick_us = ext_next_pulse_us + phase;
                play_pulses(clock, 24 * 8, 60000000UL / bpm / 24);
                TEST_ASSERT_GREATER_OR_EQUAL_UINT32(30, fired_steps.size());
                assert_steps_in_order();
                assert_steps_in_phase(16);
            }
        }
    }
}

static void test_default_external_sync_does_not_repeat_a_step_when_the_clock_slows_down()
{
    for (uint32_t extra_pulses = 0; extra_pulses < 24; extra_pulses++) {
        setUp();
        umodular::clock::uClockClass clock;
        start_external(clock, 1);
        play_pulses(clock, 24 * 4 + extra_pulses, 20833);   // 120 bpm
        play_pulses(clock, 24 * 8, 41667);                  // 60 bpm
        assert_steps_in_order();
        assert_steps_in_phase(40);
    }
}

// one pulse lost: uClock stays one pulse ahead of the count, it has to get back by tempo
static void test_default_external_sync_does_not_repeat_a_step_after_a_lost_pulse()
{
    for (uint32_t lost = 0; lost < 24; lost++) {
        setUp();
        umodular::clock::uClockClass clock;
        start_external(clock, 1);
        play_pulses(clock, 24 * 4 + lost, 20833);
        ext_next_pulse_us += 20833;
        play_pulses(clock, 24 * 8, 20833);
        assert_steps_in_order();
        TEST_ASSERT_UINT32_WITHIN(1, clock.ext_clock_tick, clock.int_clock_tick);
    }
}

static void test_default_external_sync_first_ticks_wait_for_their_pulse()
{
    umodular::clock::uClockClass clock;
    start_external(clock, 1);
    // only one pulse, there is no tempo yet: its 4 ticks and nothing more
    play_pulses(clock, 1, 41667);
    play_until(clock, 90000);
    TEST_ASSERT_EQUAL_UINT32(4, clock.tick);
    // the tick held is played by its pulse, right away
    fake_micros = 91667;
    clock.clockMe();
    TEST_ASSERT_EQUAL_UINT32(5, clock.tick);
}

static void test_default_external_continue_goes_on_from_the_same_step()
{
    umodular::clock::uClockClass clock;
    start_external(clock, 1);
    play_pulses(clock, 24 * 2 + 1, 20833);
    clock.pause();
    size_t played = fired_steps.size();
    // the external clock never stops
    play_pulses(clock, 24 * 5 + 7, 20833);
    TEST_ASSERT_EQUAL_UINT32(played, fired_steps.size());
    clock.pause();
    play_pulses(clock, 24 * 4, 20833);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(played + 14, fired_steps.size());
    assert_steps_in_order();
}

static void test_live_switch_to_external_goes_on_from_the_same_step()
{
    using Clock = umodular::clock::uClockClass;
    for (bool strict : {false, true}) {
        setUp();
        Clock clock;
        if (strict)
            clock.setStrictExternalMode(true);
        clock.setOnStep(record_ext_step);
        clock.init();
        clock.start();
        ext_next_tick_us = 5208;
        play_until(clock, 2060000);
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        ext_next_pulse_us = 2070000;
        play_pulses(clock, 24 * 4, 20833);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(30, fired_steps.size());
        assert_steps_in_order();
    }
}

static std::vector<uint32_t> output_tick_times;
static umodular::clock::uClockClass *busy_clock = nullptr;

static void record_output_tick_time(uint32_t tick)
{
    (void)tick;
    output_tick_times.push_back(fake_micros);
}

// timer_from_next_tick: a new interval is taken by the next tick (Teensy, STM32, XIAO M0),
// or by the running one (AVR, ESP32, RP2040)
static void play_strict_pulses(umodular::clock::uClockClass &clock, uint32_t &next_tick,
                               uint32_t &next_pulse, uint32_t count, uint32_t interval,
                               bool timer_from_next_tick)
{
    while (count > 0) {
        if (next_pulse <= next_tick) {
            fake_micros = next_pulse;
            next_pulse += interval;
            clock.clockMe();
            --count;
            continue;
        }
        fake_micros = uclock_tick_due_us = next_tick;
        if (timer_from_next_tick)
            next_tick += uclock_us_interval;
        clock.handleInternalClock();
        if (!timer_from_next_tick)
            next_tick += uclock_us_interval;
    }
}

static void test_strict_mode_ticks_are_evenly_spaced()
{
    using Clock = umodular::clock::uClockClass;
    for (bool timer_from_next_tick : {false, true}) {
        for (uint32_t ppqn : {1u, 4u, 24u, 48u}) {
            // where the timer is when the first pulse arrives
            for (uint32_t phase : {300u, 2600u, 5000u}) {
                setUp();
                output_tick_times.clear();
                Clock clock;
                clock.setInputPPQN(static_cast<Clock::PPQNResolution>(ppqn));
                clock.setOnOutputPPQN(record_output_tick_time);
                clock.setStrictExternalMode(true);
                clock.setClockMode(Clock::EXTERNAL_CLOCK);
                clock.init();
                clock.start();
                uint32_t next_pulse = 100000;
                uint32_t next_tick = next_pulse + phase;
                // 100 bpm, 6250us between output ticks
                play_strict_pulses(clock, next_tick, next_pulse, ppqn * 8,
                                   600000 / ppqn, timer_from_next_tick);
                TEST_ASSERT_GREATER_THAN_UINT32(96 * 6, output_tick_times.size());
                // from the third quarter on, tempo is unknown at the first one
                for (size_t i = 96 * 2 + 1; i < output_tick_times.size(); i++)
                    TEST_ASSERT_UINT32_WITHIN(100, 6250,
                        output_tick_times[i] - output_tick_times[i - 1]);
            }
        }
    }
}

static void test_strict_mode_resumes_at_the_last_tempo_after_a_stop()
{
    using Clock = umodular::clock::uClockClass;
    for (uint32_t ppqn : {1u, 2u, 4u, 8u, 12u, 24u, 48u}) {
        setUp();
        output_tick_times.clear();
        Clock clock;
        clock.setInputPPQN(static_cast<Clock::PPQNResolution>(ppqn));
        clock.setOnOutputPPQN(record_output_tick_time);
        clock.setStrictExternalMode(true);
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        clock.init();
        clock.start();
        uint32_t next_pulse = 100000;
        uint32_t next_tick = next_pulse + 2600;
        // 100 bpm, 6250us between output ticks
        play_strict_pulses(clock, next_tick, next_pulse, ppqn * 8, 600000 / ppqn, false);
        next_pulse += 3000000;
        uint32_t resumed_at = next_pulse;
        play_strict_pulses(clock, next_tick, next_pulse, ppqn * 4 + 1, 600000 / ppqn, false);
        // no pulse is lost, and the first one plays its ticks at the tempo it had before
        TEST_ASSERT_EQUAL_UINT32(96 * 12 + 1, clock.tick);
        TEST_ASSERT_EQUAL_UINT32(resumed_at, output_tick_times[96 * 8]);
        for (size_t i = 96 * 8 + 1; i < output_tick_times.size(); i++)
            TEST_ASSERT_UINT32_WITHIN(100, 6250, output_tick_times[i] - output_tick_times[i - 1]);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, clock.getTempo());
    }
}

static void test_strict_mode_follows_a_much_slower_clock()
{
    using Clock = umodular::clock::uClockClass;
    for (uint32_t ppqn : {1u, 4u, 24u}) {
        setUp();
        Clock clock;
        clock.setInputPPQN(static_cast<Clock::PPQNResolution>(ppqn));
        clock.setStrictExternalMode(true);
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        clock.init();
        clock.start();
        uint32_t next_pulse = 100000;
        uint32_t next_tick = next_pulse + 1000;
        play_strict_pulses(clock, next_tick, next_pulse, ppqn * 4, 300000 / ppqn, false);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 200.0f, clock.getTempo());
        // 5 times slower: not a stop
        play_strict_pulses(clock, next_tick, next_pulse, ppqn * 4, 1500000 / ppqn, false);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 40.0f, clock.getTempo());
    }
}

static void pulse_while_busy(uint32_t tick)
{
    record_output_tick_time(tick);
    // the next pulse arrives while the last tick of this one is being processed
    if (tick == 3)
        busy_clock->clockMe();
}

static void test_strict_mode_plays_a_pulse_received_while_busy()
{
    using Clock = umodular::clock::uClockClass;
    output_tick_times.clear();
    Clock clock;
    busy_clock = &clock;
    clock.setOnOutputPPQN(pulse_while_busy);
    clock.setStrictExternalMode(true);
    clock.setClockMode(Clock::EXTERNAL_CLOCK);
    clock.init();
    clock.start();
    fake_micros = 100000;
    clock.clockMe();
    for (uint32_t i = 0; i < 3; i++) {
        fake_micros += 5208;
        uclock_tick_due_us = fake_micros;
        clock.handleInternalClock();
    }
    // tick 4 belongs to that pulse, it doesn't wait for the next timer tick
    TEST_ASSERT_EQUAL_UINT32(5, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(5, output_tick_times.size());
    TEST_ASSERT_EQUAL_UINT32(3, clock.getExternalTicksRemaining());
    TEST_ASSERT_EQUAL_UINT16(0, clock.getIntOverflowCounter());
}

static void test_leaving_strict_mode_gives_the_timer_back_to_the_tempo()
{
    using Clock = umodular::clock::uClockClass;
    for (bool to_internal : {false, true}) {
        setUp();
        Clock clock;
        clock.setStrictExternalMode(true);
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        clock.init();
        clock.start();
        uint32_t next_pulse = 100000;
        uint32_t next_tick = next_pulse + 1000;
        // leave it with the timer in the middle of an alignment
        play_strict_pulses(clock, next_tick, next_pulse, 48, 25000, false);
        clock.strict_timer_us = 3000;
        uclock_us_interval = 3000;
        if (to_internal)
            clock.setClockMode(Clock::INTERNAL_CLOCK);
        else
            clock.setStrictExternalMode(false);
        clock.clock_state = Clock::STARTED;
        clock.handleInternalClock();
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, clock.tempo);
        TEST_ASSERT_UINT32_WITHIN(100, 6250, uclock_us_interval);
        TEST_ASSERT_EQUAL_UINT32(0, clock.strict_timer_us);
    }
}

static void test_external_tempo_reads_without_an_interval_buffer()
{
    for (bool strict : {false, true}) {
        setUp();
        umodular::clock::uClockClass clock;
        clock.setStrictExternalMode(strict);
        clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
        clock.init();
        TEST_ASSERT_NULL(clock.ext_interval_buffer);
        fake_micros = 1000;
        clock.start();
        for (uint32_t i = 0; i < 24; i++) {
            fake_micros += 20833;
            clock.clockMe();
        }
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 120.0f, clock.getTempo());
        for (uint32_t i = 0; i < 24; i++) {
            fake_micros += 27778;
            clock.clockMe();
        }
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, clock.getTempo());
        // back to the internal tempo after a new start with no pulses
        clock.start();
        TEST_ASSERT_EQUAL_FLOAT(clock.tempo, clock.getTempo());
    }
}

static void test_interval_buffer_smooths_tempo_and_checks_its_size()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.init();
    clock.setExtIntervalBuffer(0);
    TEST_ASSERT_NULL(clock.ext_interval_buffer);
    // it can be set after init(), and only once
    clock.setExtIntervalBuffer(1000);
    TEST_ASSERT_EQUAL_UINT32(254, clock.ext_interval_buffer_size);
    clock.setExtIntervalBuffer(8);
    TEST_ASSERT_EQUAL_UINT32(254, clock.ext_interval_buffer_size);
    fake_micros = 1000;
    clock.start();
    clock.clockMe();
    for (uint32_t i = 0; i < 24; i++) {
        fake_micros += i % 2 ? 19833 : 21833;
        clock.clockMe();
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 120.0f, clock.getTempo());
}

static void test_ppqn_change_keeps_position_on_long_runs()
{
    umodular::clock::uClockClass clock;
    clock.init();
    // days of playing, tick * resolution doesn't fit 32 bits
    clock.tick = 96UL * 20000000UL + 25;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_24);
    // tick 24, the 6 of the new resolution, was already played
    TEST_ASSERT_EQUAL_UINT32(24UL * 20000000UL + 7, clock.tick);
}

static void test_midi_song_position_continues_from_the_given_step()
{
    for (bool strict : {false, true}) {
        setUp();
        umodular::clock::uClockClass clock;
        clock.setStrictExternalMode(strict);
        start_external(clock, 1);
        play_pulses(clock, 24, 20833);
        clock.stop();
        fired_steps.clear();
        // song position 10 (16th notes), then continue
        clock.start();
        clock.resetCountersToPosition(10 * (clock.getOutputPPQN() / 4));
        play_pulses(clock, 24 * 2, 20833);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(8, fired_steps.size());
        for (size_t i = 0; i < fired_steps.size(); i++)
            TEST_ASSERT_EQUAL_UINT32(10 + i, fired_steps[i]);
    }
}

static void test_raising_output_ppqn_while_playing_keeps_steps_running()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.init();
    clock.clock_state = umodular::clock::uClockClass::STARTED;
    run_until_tick(clock, 96 * 4);
    TEST_ASSERT_EQUAL_UINT32(16, fired_steps.size());
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_480);
    TEST_ASSERT_EQUAL_UINT32(480 * 4, clock.tick);
    run_until_tick(clock, 480 * 8);
    TEST_ASSERT_EQUAL_UINT32(32, fired_steps.size());
    assert_steps_in_order();
}

static void test_shuffle_template_is_accepted_before_init()
{
    const int8_t shuffle[] = {0, 6};
    umodular::clock::uClockClass clock;
    clock.setOnStep(record_step);
    clock.setShuffleTemplate(shuffle, 2);
    TEST_ASSERT_EQUAL_INT8(6, clock.getShuffleOffset(1));
}

static void test_old_stopped_spelling_still_compiles()
{
    TEST_ASSERT_EQUAL(umodular::clock::uClockClass::STOPPED, umodular::clock::uClockClass::STOPED);
}

static void test_reduced_ppqn_recovers_counters_above_new_references()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.mod_clock_counter = 3;
    clock.tracks[0].mod_step_counter = 20;
    clock.sync_callbacks[0].mod_counter = 3;

    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_48);
    clock.clock_state = umodular::clock::uClockClass::STARTED;
    run_until_tick(clock, 1);

    TEST_ASSERT_EQUAL_UINT16(1, clock.mod_clock_counter);
    TEST_ASSERT_EQUAL_UINT8(1, clock.tracks[0].mod_step_counter);
    TEST_ASSERT_EQUAL_UINT16(1, clock.sync_callbacks[0].mod_counter);
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_count);
    TEST_ASSERT_EQUAL_UINT32(1, fired_steps.size());
}

static void test_output_tick_end_runs_after_sync_and_step_callbacks()
{
    umodular::clock::uClockClass clock;
    clock.setOnSync(umodular::clock::uClockClass::PPQN_96, record_order_sync);
    clock.setOnStep(record_order_step);
    clock.setOnOutputPPQNEnd(record_order_end);
    clock.init();
    clock.clock_state = umodular::clock::uClockClass::STARTED;

    clock.handleInternalClock();

    const uint8_t expected_order[] = {1, 2, 3};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected_order, callback_order.data(), 3);
}

static void test_strict_external_clock_allows_only_one_output_group_per_pulse()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();

    TEST_ASSERT_EQUAL_UINT32(1, sync_24_count);
    TEST_ASSERT_EQUAL_UINT32(1, clock.tick);

    for (uint8_t i = 0; i < 10; i++) {
        fake_micros += 1000;
        clock.handleInternalClock();
    }

    TEST_ASSERT_EQUAL_UINT32(4, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_count);
}

static void test_back_to_back_external_pulses_preserve_both_output_groups()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();
    clock.clockMe();

    TEST_ASSERT_EQUAL_UINT32(2, clock.ext_clock_tick);
    TEST_ASSERT_EQUAL_UINT32(2, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_count);
    TEST_ASSERT_EQUAL_UINT16(6, clock.getExternalTicksRemaining());

    for (uint8_t i = 0; i < 10; i++)
        clock.handleInternalClock();

    TEST_ASSERT_EQUAL_UINT32(8, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(2, sync_24_count);
}

static void assert_low_ppqn_pulse_budget(
    umodular::clock::uClockClass::PPQNResolution input_ppqn,
    uint32_t expected_output_ticks,
    uint32_t expected_sync_ticks)
{
    umodular::clock::uClockClass clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setInputPPQN(input_ppqn);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();
    while (clock.getExternalTicksRemaining() > 0) {
        fake_micros += 1000;
        clock.handleInternalClock();
    }

    TEST_ASSERT_EQUAL_UINT32(1, clock.ext_clock_tick);
    TEST_ASSERT_EQUAL_UINT32(expected_output_ticks, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(expected_sync_ticks, sync_24_ticks.size());
    for (uint32_t index = 0; index < sync_24_ticks.size(); index++)
        TEST_ASSERT_EQUAL_UINT32(index, sync_24_ticks[index]);

    for (uint8_t attempt = 0; attempt < 10; attempt++)
        clock.handleInternalClock();
    TEST_ASSERT_EQUAL_UINT32(expected_output_ticks, clock.tick);
}

static void test_strict_external_ppqn_4_pulse_authorizes_quarter_group()
{
    assert_low_ppqn_pulse_budget(
        umodular::clock::uClockClass::PPQN_4, 24, 6);
}

static void test_strict_external_ppqn_16_pulse_authorizes_six_output_ticks()
{
    assert_low_ppqn_pulse_budget(
        umodular::clock::uClockClass::PPQN_16, 6, 2);
}

static void test_strict_external_ppqn_1_pulse_authorizes_full_quarter()
{
    assert_low_ppqn_pulse_budget(
        umodular::clock::uClockClass::PPQN_1, 96, 24);
}

static void test_live_switch_to_ppqn_1_external_clock_keeps_timer_progressing()
{
    umodular::clock::uClockClass clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.handleInternalClock();
    clock.setInputPPQN(umodular::clock::uClockClass::PPQN_1);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);

    fake_micros = 501000;
    clock.clockMeAt(fake_micros);
    for (uint8_t index = 1; index < 96; index++) {
        fake_micros += 5208;
        clock.handleInternalClock();
    }

    TEST_ASSERT_EQUAL_UINT8(umodular::clock::uClockClass::STARTED,
                            clock.clock_state);
    TEST_ASSERT_EQUAL_UINT32(96, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(24, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT16(0, clock.getExternalTicksRemaining());
}

static void test_late_ppqn_1_pulse_does_not_burst_pending_ticks()
{
    umodular::clock::uClockClass clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setInputPPQN(umodular::clock::uClockClass::PPQN_1);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMeAt(fake_micros);
    TEST_ASSERT_EQUAL_UINT32(1, clock.tick);
    TEST_ASSERT_EQUAL_UINT16(95, clock.getExternalTicksRemaining());

    fake_micros = 501000;
    clock.clockMeAt(fake_micros);

    TEST_ASSERT_EQUAL_UINT32(2, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT16(94, clock.getExternalTicksRemaining());
}

static void test_reentering_external_mode_discards_stale_authorization()
{
    umodular::clock::uClockClass clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setInputPPQN(umodular::clock::uClockClass::PPQN_1);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMeAt(fake_micros);
    TEST_ASSERT_EQUAL_UINT16(95, clock.getExternalTicksRemaining());

    clock.setClockMode(umodular::clock::uClockClass::INTERNAL_CLOCK);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);

    TEST_ASSERT_EQUAL_UINT16(0, clock.getExternalTicksRemaining());
}

static void test_reentrant_internal_callback_does_not_advance_twice()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.clock_state = umodular::clock::uClockClass::STARTED;
    request_reentrant_tick = true;

    clock.handleInternalClock();

    TEST_ASSERT_EQUAL_UINT32(1, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_count);
    TEST_ASSERT_EQUAL_UINT16(0, clock.getIntOverflowCounter());
    TEST_ASSERT_FALSE(clock.isTraceFrozen());

    clock.traceEvent(umodular::clock::uClockClass::TRACE_EXTERNAL_PULSE);
    umodular::clock::uClockClass::TraceEvent event;
    bool found_following_pulse = false;
    while (clock.popTraceEvent(event)) {
        if (event.type == umodular::clock::uClockClass::TRACE_EXTERNAL_PULSE)
            found_following_pulse = true;
    }
    TEST_ASSERT_TRUE(found_following_pulse);
}

static void test_external_tempo_ignores_short_startup_interval()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();
    fake_micros += 11354;
    clock.clockMe();
    fake_micros += 33333;
    clock.clockMe();
    fake_micros += 33334;
    clock.clockMe();

    TEST_ASSERT_FLOAT_WITHIN(0.01f, 75.0f, clock.getTempo());
}

static void test_timestamped_external_pulses_ignore_delivery_latency()
{
    umodular::clock::uClockClass clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setInputPPQN(umodular::clock::uClockClass::PPQN_1);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.init();
    clock.start();

    fake_micros = 9000000;
    clock.clockMeAt(1000000);
    clock.clockMeAt(1500000);
    clock.clockMeAt(2000000);
    clock.clockMeAt(2500000);

    TEST_ASSERT_EQUAL_UINT32(4, clock.ext_clock_tick);
    TEST_ASSERT_EQUAL_UINT32(500000, clock.ext_interval);
    TEST_ASSERT_EQUAL_UINT32(500000, clock.getLastAcceptedExternalInterval());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 120.0f, clock.getTempo());
}

static void test_ppqn_1_tempo_tracks_each_new_interval()
{
    umodular::clock::uClockClass clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setInputPPQN(umodular::clock::uClockClass::PPQN_1);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.init();
    clock.start();

    clock.clockMeAt(1000000);
    clock.clockMeAt(1500000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 120.0f, clock.getTempo());

    clock.clockMeAt(2500000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 60.0f, clock.getTempo());
}

static void test_ppqn_1_phase_slew_aligns_next_quarter_boundary()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOutputPPQN(umodular::clock::uClockClass::PPQN_96);
    clock.setInputPPQN(umodular::clock::uClockClass::PPQN_1);
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnStep(record_step);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    clock.clockMeAt(1000000);
    for (uint8_t index = 0; index < 70; index++)
        timer_tick(clock);
    TEST_ASSERT_EQUAL_UINT32(71, clock.tick);

    clock.clockMeAt(1500000);

    TEST_ASSERT_EQUAL_UINT32(72, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(120, clock.getExternalTicksRemaining());
    TEST_ASSERT_EQUAL_UINT32(4132, uclock_us_interval);

    for (uint8_t index = 1; index < 121; index++)
        timer_tick(clock);
    TEST_ASSERT_EQUAL_UINT32(192, clock.tick);

    clock.clockMeAt(2000000);
    TEST_ASSERT_EQUAL_UINT32(193, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(192, fired_ticks.back());
    TEST_ASSERT_EQUAL_UINT32(48, sync_24_ticks.back());
}

static void test_internal_beat_sync_slews_without_changing_tick_sequence()
{
    umodular::clock::uClockClass clock;
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    timer_tick(clock);

    fake_micros = 126000;
    TEST_ASSERT_TRUE(clock.syncInternalClockToBeat(fake_micros));
    TEST_ASSERT_EQUAL_INT32(125000, clock.getInternalPhaseCorrectionUs());
    TEST_ASSERT_EQUAL_UINT16(96, clock.getInternalPhaseSlewTicksRemaining());

    for (uint16_t index = 0; index < 96; index++) {
        fake_micros += 5208;
        timer_tick(clock);
    }

    TEST_ASSERT_EQUAL_UINT16(0, clock.getInternalPhaseSlewTicksRemaining());
    TEST_ASSERT_EQUAL_UINT32(97, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(25, sync_24_ticks.size());
    for (uint32_t index = 0; index < sync_24_ticks.size(); index++)
        TEST_ASSERT_EQUAL_UINT32(index, sync_24_ticks[index]);
}

// the beat can be told late: its time can be older than the last tick
static void test_internal_beat_sync_accepts_a_beat_older_than_the_last_tick()
{
    using Clock = umodular::clock::uClockClass;
    for (int32_t offset : {-200000, -7000, -1000, 0, 1000, 7000, 200000}) {
        setUp();
        Clock clock;
        clock.init();
        clock.start();
        fake_micros = 1000000;
        // up to tick 96, a beat
        for (uint32_t i = 0; i < 97; i++) {
            fake_micros += 5208;
            timer_tick(clock);
        }
        TEST_ASSERT_TRUE(clock.syncInternalClockToBeat(fake_micros + offset));
        TEST_ASSERT_EQUAL_INT32(offset, clock.getInternalPhaseCorrectionUs());
        // the same beat, told 20 ticks later
        uint32_t beat = fake_micros + offset;
        for (uint32_t i = 0; i < 20; i++) {
            fake_micros += 5208;
            timer_tick(clock);
        }
        TEST_ASSERT_TRUE(clock.syncInternalClockToBeat(beat));
        TEST_ASSERT_EQUAL_INT32(offset, clock.getInternalPhaseCorrectionUs());
    }
}

static void test_early_external_pulse_catches_up_without_skipping_callbacks()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();
    fake_micros = 21000;
    clock.clockMe();

    TEST_ASSERT_EQUAL_UINT32(2, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT16(6, clock.external_ticks_remaining);

    while (clock.getExternalTicksRemaining() > 0)
        clock.handleInternalClock();

    const uint32_t expected_ticks[] = {0, 1};
    TEST_ASSERT_EQUAL_UINT32(8, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(2, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_ticks, sync_24_ticks.data(), 2);
}

static void test_external_clock_resumes_after_dropout_without_resetting_position()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();
    fake_micros = 21000;
    clock.clockMe();
    TEST_ASSERT_EQUAL_UINT32(20000, clock.getLastAcceptedExternalInterval());

    for (uint8_t i = 0; i < 10; i++) {
        fake_micros += 1000;
        clock.handleInternalClock();
    }
    TEST_ASSERT_EQUAL_UINT32(8, clock.tick);

    fake_micros += 81000;
    for (uint8_t i = 0; i < 10; i++)
        clock.handleInternalClock();
    TEST_ASSERT_EQUAL_UINT32(8, clock.tick);
    TEST_ASSERT_EQUAL_UINT8(umodular::clock::uClockClass::STARTED, clock.clock_state);
    TEST_ASSERT_TRUE(clock.isExternalClockStalled());

    clock.clockMe();
    TEST_ASSERT_FALSE(clock.isExternalClockStalled());
    TEST_ASSERT_EQUAL_UINT32(20000, clock.getLastAcceptedExternalInterval());

    fake_micros += 20000;
    clock.clockMe();

    while (clock.getExternalTicksRemaining() > 0)
        clock.handleInternalClock();

    const uint32_t expected_ticks[] = {0, 1, 2, 3};
    TEST_ASSERT_EQUAL_UINT32(16, clock.tick);
    TEST_ASSERT_EQUAL_UINT32(4, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_ticks, sync_24_ticks.data(), 4);
    TEST_ASSERT_EQUAL_UINT32(20000, clock.getLastAcceptedExternalInterval());
}

static void test_external_tempo_changes_do_not_duplicate_or_skip_sync_ticks()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    const uint32_t pulse_intervals[] = {
        21000, 21000, 18000, 18000, 25000, 25000, 16000, 30000
    };
    for (uint32_t pulse = 0; pulse < 32; pulse++) {
        uint8_t timer_ticks_before_pulse = pulse % 4;
        for (uint8_t tick_index = 0; tick_index < timer_ticks_before_pulse; tick_index++) {
            fake_micros += 1000;
            clock.handleInternalClock();
        }
        fake_micros += pulse_intervals[pulse % 8];
        clock.clockMe();
    }

    while (clock.getExternalTicksRemaining() > 0)
        clock.handleInternalClock();

    TEST_ASSERT_EQUAL_UINT32(32, sync_24_ticks.size());
    for (uint32_t i = 0; i < sync_24_ticks.size(); i++)
        TEST_ASSERT_EQUAL_UINT32(i, sync_24_ticks[i]);
}

static void test_external_continue_preserves_position_and_start_rewinds()
{
    umodular::clock::uClockClass clock;
    clock.setClockMode(umodular::clock::uClockClass::EXTERNAL_CLOCK);
    clock.setStrictExternalMode(true);
    clock.setOnSync(umodular::clock::uClockClass::PPQN_24, record_sync_24);
    clock.init();
    clock.start();

    fake_micros = 1000;
    clock.clockMe();
    while (clock.getExternalTicksRemaining() > 0) {
        fake_micros += 1000;
        clock.handleInternalClock();
    }

    clock.pause();
    clock.pause();
    fake_micros += 20000;
    clock.clockMe();

    TEST_ASSERT_EQUAL_UINT32(2, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT32(1, sync_24_ticks[1]);

    clock.start();
    fake_micros += 20000;
    clock.clockMe();

    TEST_ASSERT_EQUAL_UINT32(3, sync_24_ticks.size());
    TEST_ASSERT_EQUAL_UINT32(0, sync_24_ticks[2]);
}

static void test_mid_cycle_shuffle_activation_does_not_add_a_step()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.init();
    clock.clock_state = umodular::clock::uClockClass::STARTED;
    run_until_tick(clock, 10);

    int8_t shuffle_template[] = {8, -8};
    clock.setShuffleTemplate(shuffle_template, 2);
    clock.setShuffle(true);
    run_until_tick(clock, 40);

    const uint32_t expected_steps[] = {0, 1};
    const uint32_t expected_ticks[] = {0, 16};
    TEST_ASSERT_EQUAL_UINT32(2, fired_steps.size());
    TEST_ASSERT_EQUAL_UINT32(2, fired_ticks.size());
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_steps, fired_steps.data(), 2);
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_ticks, fired_ticks.data(), 2);
}

static void test_shuffle_length_is_next_offset_minus_current_offset()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.init();
    clock.clock_state = umodular::clock::uClockClass::STARTED;

    int8_t shuffle_template[] = {8, -8};
    clock.setShuffleTemplate(shuffle_template, 2);
    clock.setShuffle(true);
    run_until_tick(clock, 40);

    const int16_t expected_lengths[] = {-16, 16};
    TEST_ASSERT_EQUAL_UINT32(2, shuffle_lengths.size());
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected_lengths, shuffle_lengths.data(), 2);
}

static void test_shuffle_offset_wraps_at_template_size()
{
    umodular::clock::uClockClass clock;
    clock.setOnStep(record_step);
    clock.init();

    int8_t shuffle_template[] = {3, -5, 7};
    clock.setShuffleTemplate(shuffle_template, 3);

    TEST_ASSERT_EQUAL_INT8(3, clock.getShuffleOffset(0));
    TEST_ASSERT_EQUAL_INT8(-5, clock.getShuffleOffset(1));
    TEST_ASSERT_EQUAL_INT8(7, clock.getShuffleOffset(2));
    TEST_ASSERT_EQUAL_INT8(3, clock.getShuffleOffset(3));
}

static void test_live_shuffle_update_preserves_latched_step()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.init();
    clock.clock_state = umodular::clock::uClockClass::STARTED;

    int8_t initial_template[] = {8, -8};
    clock.setShuffleTemplate(initial_template, 2);
    clock.setShuffle(true);
    run_until_tick(clock, 10);

    int8_t updated_template[] = {8, 8};
    clock.setShuffleTemplate(updated_template, 2);
    run_until_tick(clock, 60);

    const uint32_t expected_steps[] = {0, 1, 2};
    const uint32_t expected_ticks[] = {8, 16, 56};
    TEST_ASSERT_EQUAL_UINT32(3, fired_steps.size());
    TEST_ASSERT_EQUAL_UINT32(3, fired_ticks.size());
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_steps, fired_steps.data(), 3);
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_ticks, fired_ticks.data(), 3);
}

// where each step has to play: n * 24 + its offset, never before the clock starts
static void assert_steps_in_place(const int8_t *shuffle, uint8_t size, size_t from = 0)
{
    for (size_t i = from; i < fired_steps.size(); i++) {
        int32_t place = (int32_t)fired_steps[i] * 24 + shuffle[fired_steps[i] % size];
        TEST_ASSERT_EQUAL_INT32(place < 0 ? 0 : place, fired_ticks[i]);
    }
}

static void test_shuffle_plays_each_step_in_its_place_from_the_start()
{
    // early first step, opposite offsets, and the biggest ones
    const int8_t templates[][2] = {{0, 12}, {-4, 0}, {-4, 6}, {6, -6}, {-23, 0}, {0, -23}, {23, 23}, {11, -12}};
    for (const auto &shuffle : templates) {
        for (bool before_start : {false, true}) {
            setUp();
            umodular::clock::uClockClass clock;
            callback_clock = &clock;
            clock.setOnStep(record_step);
            clock.init();
            clock.setShuffleTemplate(shuffle, 2);
            if (before_start)
                clock.setShuffle(true);
            clock.start();
            clock.setShuffle(true);
            run_until_tick(clock, 24 * 16);
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(15, fired_steps.size());
            assert_steps_in_order();
            assert_steps_in_place(shuffle, 2);
        }
    }
}

// steps can't cross: one that should play before the last one waits for it
static void test_shuffle_offsets_that_overlap_keep_the_rate()
{
    const int8_t templates[][2] = {{12, -12}, {10, -20}, {23, -23}};
    for (const auto &shuffle : templates) {
        setUp();
        umodular::clock::uClockClass clock;
        callback_clock = &clock;
        clock.setOnStep(record_step);
        clock.init();
        clock.setShuffleTemplate(shuffle, 2);
        clock.setShuffle(true);
        clock.start();
        run_until_tick(clock, 24 * 16);
        assert_steps_in_order();
        TEST_ASSERT_EQUAL_UINT32(16, fired_steps.size());
        for (size_t i = 0; i < fired_steps.size(); i++)
            TEST_ASSERT_EQUAL_UINT32(i % 2 ? fired_ticks[i - 1] + 1 : i * 24 + shuffle[0], fired_ticks[i]);
    }
}

// turning it on and off at any moment never loses a step
static void test_shuffle_can_be_switched_at_any_tick()
{
    const int8_t templates[][2] = {{0, 2}, {0, 12}, {0, 23}, {0, -6}, {6, -6}, {-4, 0}};
    const int8_t straight[] = {0, 0};
    for (const auto &shuffle : templates) {
        for (uint32_t off = 24; off < 72; off++) {
            for (uint32_t on : {off + 1, off + 13, off + 30, 0u}) {
                setUp();
                umodular::clock::uClockClass clock;
                callback_clock = &clock;
                clock.setOnStep(record_step);
                clock.init();
                clock.setShuffleTemplate(shuffle, 2);
                clock.setShuffle(true);
                clock.start();
                run_until_tick(clock, off);
                clock.setShuffle(false);
                TEST_ASSERT_EQUAL_INT(0, clock.getShuffleLength());
                if (on > 0) {
                    run_until_tick(clock, on);
                    clock.setShuffle(true);
                }
                run_until_tick(clock, 24 * 12);
                assert_steps_in_order();
                assert_steps_in_place(on > 0 ? shuffle : straight, 2, 6);
            }
        }
    }
}

static void test_shuffle_stays_in_place_after_the_position_changes()
{
    const int8_t shuffle[] = {-4, 6};
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.init();
    clock.setShuffleTemplate(shuffle, 2);
    clock.setShuffle(true);
    clock.start();
    run_until_tick(clock, 50);
    clock.resetCountersToPosition(24 * 33);
    fired_steps.clear();
    fired_ticks.clear();
    run_until_tick(clock, 24 * 40);
    TEST_ASSERT_EQUAL_UINT32(33, fired_steps[0]);
    for (size_t i = 1; i < fired_steps.size(); i++)
        TEST_ASSERT_EQUAL_UINT32(fired_steps[i - 1] + 1, fired_steps[i]);
    assert_steps_in_place(shuffle, 2);
}

// the template can be set before the resolution, its range is the one of the resolution in use
static void test_shuffle_template_does_not_depend_on_the_setup_order()
{
    using Clock = umodular::clock::uClockClass;
    const int8_t shuffle[] = {0, 60};
    Clock clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.setShuffleTemplate(shuffle, 2);
    TEST_ASSERT_EQUAL_INT8(23, clock.getShuffleOffset(1));
    clock.setOutputPPQN(Clock::PPQN_480);
    TEST_ASSERT_EQUAL_INT8(60, clock.getShuffleOffset(1));
    clock.init();
    clock.setShuffle(true);
    clock.start();
    run_until_tick(clock, 480);
    const uint32_t expected_ticks[] = {0, 180, 240, 420};
    TEST_ASSERT_EQUAL_UINT32(4, fired_ticks.size());
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_ticks, fired_ticks.data(), 4);
}

static void test_shuffle_length_fits_high_resolutions()
{
    using Clock = umodular::clock::uClockClass;
    const int8_t shuffle[] = {80, -80};
    Clock clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.setOutputPPQN(Clock::PPQN_384);
    clock.init();
    clock.setShuffleTemplate(shuffle, 2);
    clock.setShuffle(true);
    clock.start();
    run_until_tick(clock, 384);
    const int32_t expected_lengths[] = {-160, 160, -160, 160};
    for (size_t i = 0; i < 4; i++)
        TEST_ASSERT_EQUAL_INT32(expected_lengths[i], shuffle_lengths[i]);
}

// registered while playing: starts at the next step, not from the first one
static void test_step_callback_can_be_set_while_playing()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.init();
    clock.start();
    run_until_tick(clock, 100);
    clock.setOnStep(record_step);
    run_until_tick(clock, 200);
    const uint32_t expected_steps[] = {5, 6, 7, 8};
    const uint32_t expected_ticks[] = {120, 144, 168, 192};
    TEST_ASSERT_EQUAL_UINT32(4, fired_steps.size());
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_steps, fired_steps.data(), 4);
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected_ticks, fired_ticks.data(), 4);
}

// a second registration swaps the callback, the tracks stay as they are
static void test_step_callback_can_be_replaced()
{
    umodular::clock::uClockClass clock;
    callback_clock = &clock;
    clock.setOnStep(record_step);
    clock.setOnStep(record_step_replaced);
    clock.init();
    clock.start();
    run_until_tick(clock, 48);
    TEST_ASSERT_EQUAL_UINT32(2, replaced_step_count);
    TEST_ASSERT_EQUAL_UINT32(0, fired_steps.size());
}

static void test_changing_output_ppqn_keeps_tempo_and_never_repeats_a_step()
{
    using Clock = umodular::clock::uClockClass;
    const Clock::PPQNResolution resolutions[] = {Clock::PPQN_24, Clock::PPQN_48, Clock::PPQN_96, Clock::PPQN_384, Clock::PPQN_480, Clock::PPQN_960};
    const int8_t shuffle[] = {-2, 3};
    // the timer always belongs to the global uClock
    callback_clock = &uClock;
    uClock.setOnStep(record_step);
    uClock.setShuffleTemplate(shuffle, 2);
    for (bool shuffled : {false, true}) {
        for (auto from : resolutions) {
            for (auto to : resolutions) {
                for (uint32_t change_at = from; change_at <= from + from / 4u; change_at += from > 96 ? 7 : 1) {
                    uClock.stop();
                    uClock.setOutputPPQN(from);
                    uClock.init();
                    uClock.setShuffle(shuffled);
                    uClock.setTempo(120);
                    fired_steps.clear();
                    uClock.start();
                    run_until_tick(uClock, change_at);
                    uClock.setOutputPPQN(to);
                    TEST_ASSERT_EQUAL_UINT32(uClock.bpmToMicroSeconds(120), uclock_us_interval);
                    TEST_ASSERT_UINT32_WITHIN(500000 / to + 1, (uint64_t)change_at * 500000 / from, (uint64_t)uClock.tick * 500000 / to);
                    run_until_tick(uClock, to * 3u);
                    assert_steps_in_order();
                    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(12, fired_steps.size());
                }
            }
        }
    }
    uClock.stop();
    uClock.setShuffle(false);
    uClock.setOutputPPQN(Clock::PPQN_96);
}

static void test_changing_output_ppqn_in_strict_mode_keeps_the_pulses_in_place()
{
    using Clock = umodular::clock::uClockClass;
    uClock.setStrictExternalMode(true);
    uClock.setOutputPPQN(Clock::PPQN_96);
    uClock.init();
    uClock.setTempo(100);
    uClock.setClockMode(Clock::EXTERNAL_CLOCK);
    fake_micros = 1000;
    uClock.start();
    uint32_t next_pulse = 100000;
    uint32_t next_tick = next_pulse + 1000;
    play_strict_pulses(uClock, next_tick, next_pulse, 24 * 2 + 1, 25000, false);
    uClock.setOutputPPQN(Clock::PPQN_480);
    play_strict_pulses(uClock, next_tick, next_pulse, 24 * 2, 25000, false);
    // the tick just played belongs to the last pulse
    TEST_ASSERT_EQUAL_UINT32(480 * 4 + 1, uClock.tick);
    uClock.stop();
    uClock.setStrictExternalMode(false);
    uClock.setClockMode(Clock::INTERNAL_CLOCK);
    uClock.setOutputPPQN(Clock::PPQN_96);
}

// only what can be played right is accepted
static void test_resolutions_have_to_divide_the_output_one()
{
    using Clock = umodular::clock::uClockClass;
    Clock clock;
    clock.setOnSync(Clock::PPQN_96, record_sync_24);
    clock.init();
    clock.start();
    run_until_tick(clock, 10);
    // 96 PPQN can't be played from 48
    clock.setOutputPPQN(Clock::PPQN_48);
    TEST_ASSERT_EQUAL(Clock::PPQN_96, clock.getOutputPPQN());
    TEST_ASSERT_EQUAL_UINT32(10, clock.tick);
    clock.setOutputPPQN(Clock::PPQN_960);
    TEST_ASSERT_EQUAL(Clock::PPQN_960, clock.getOutputPPQN());
    clock.setOnSync(Clock::PPQN_384, record_sync_4);
    TEST_ASSERT_EQUAL_UINT8(1, clock.sync_callback_size);

    Clock input;
    input.setOutputPPQN(Clock::PPQN_24);
    input.setInputPPQN(Clock::PPQN_16);
    TEST_ASSERT_EQUAL(Clock::PPQN_24, input.input_ppqn);
    input.setInputPPQN(Clock::PPQN_8);
    TEST_ASSERT_EQUAL(Clock::PPQN_8, input.input_ppqn);
    // the same rule when the output changes: 8 PPQN can't drive 12
    input.setOutputPPQN(Clock::PPQN_12);
    TEST_ASSERT_EQUAL(Clock::PPQN_24, input.getOutputPPQN());
    input.setOutputPPQN(Clock::PPQN_16);
    TEST_ASSERT_EQUAL(Clock::PPQN_16, input.getOutputPPQN());
}

static void test_changing_input_ppqn_while_playing_keeps_tempo_and_position()
{
    using Clock = umodular::clock::uClockClass;
    for (bool strict : {false, true}) {
        for (uint32_t to : {1u, 4u, 12u, 48u}) {
            setUp();
            Clock clock;
            clock.setStrictExternalMode(strict);
            start_external(clock, 8);
            play_pulses(clock, 24 * 8, 20833);
            uint32_t tick = clock.tick;
            clock.setInputPPQN(static_cast<Clock::PPQNResolution>(to));
            TEST_ASSERT_EQUAL_UINT32(tick, clock.tick);
            // the same clock at the new rate, its first pulse is on the next beat
            for (uint32_t i = 0; i < to * 8; i++) {
                play_pulses(clock, 1, 500000 / to);
                TEST_ASSERT_FLOAT_WITHIN(8.0f, 120.0f, clock.tempo);
            }
            TEST_ASSERT_UINT32_WITHIN(96 / to + 2, 96 * 16, clock.tick);
            assert_steps_in_order();
        }
    }
}

static void test_back_to_internal_clock_while_waiting_for_the_external_one()
{
    using Clock = umodular::clock::uClockClass;
    for (bool strict : {false, true}) {
        for (uint32_t pulses : {0u, 1u, 2u}) {
            setUp();
            Clock clock;
            clock.setStrictExternalMode(strict);
            clock.setOnStep(record_ext_step);
            clock.init();
            clock.start();
            run_until_tick(clock, 50);
            clock.setClockMode(Clock::EXTERNAL_CLOCK);
            for (uint32_t i = 0; i < pulses; i++) {
                fake_micros += 20833;
                clock.clockMe();
            }
            clock.setClockMode(Clock::INTERNAL_CLOCK);
            TEST_ASSERT_EQUAL(Clock::STARTED, clock.clock_state);
            run_until_tick(clock, 24 * 6);
            assert_steps_in_order();
            // it doesn't start by itself
            clock.stop();
            clock.setClockMode(Clock::EXTERNAL_CLOCK);
            clock.setClockMode(Clock::INTERNAL_CLOCK);
            TEST_ASSERT_EQUAL(Clock::STOPPED, clock.clock_state);
        }
    }
}

static void test_tempo_set_before_init_is_used_with_external_clock()
{
    using Clock = umodular::clock::uClockClass;
    uClock.stop();
    uClock.setTempo(90);
    uClock.setClockMode(Clock::EXTERNAL_CLOCK);
    uClock.init();
    TEST_ASSERT_EQUAL_UINT32(uClock.bpmToMicroSeconds(90), uclock_us_interval);
    uClock.setClockMode(Clock::INTERNAL_CLOCK);
    uClock.setTempo(120);
}

static void test_trace_freezes_after_first_anomaly()
{
    using Clock = umodular::clock::uClockClass;
    Clock clock;
    clock.clearTrace();

    clock.traceEvent(Clock::TRACE_STEP_FIRE, 0, 4);
    clock.traceEvent(Clock::TRACE_INVALID_STATE, 0, 5);
    clock.traceEvent(Clock::TRACE_STEP_FIRE, 0, 6);

    TEST_ASSERT_TRUE(clock.isTraceFrozen());
    TEST_ASSERT_EQUAL_UINT32(1, clock.getTraceDroppedCount());

    Clock::TraceEvent event;
    TEST_ASSERT_TRUE(clock.popTraceEvent(event));
    TEST_ASSERT_EQUAL_UINT8(Clock::TRACE_STEP_FIRE, event.type);
    TEST_ASSERT_TRUE(clock.popTraceEvent(event));
    TEST_ASSERT_EQUAL_UINT8(Clock::TRACE_INVALID_STATE, event.type);
    TEST_ASSERT_FALSE(clock.popTraceEvent(event));

    clock.clearTrace();
    TEST_ASSERT_FALSE(clock.isTraceFrozen());
    TEST_ASSERT_EQUAL_UINT32(0, clock.getTraceDroppedCount());
}

static bool restart_every_bar = false;
static uint32_t restarts = 0;
static void restart_at_bar_sync_24(uint32_t tick)
{
    ++sync_24_count;
    if (restart_every_bar && tick == 96) {
        callback_clock->resetPosition();
        ++restarts;
    }
}

// Back to the start of the bar from the bar's own sync callback, as a sequencer's "restart on the
// next bar" does: the clock has to keep to the external pulses. resetCounters() there drops the
// rest of the pulse's ticks, so every later sync tick comes a pulse late.
static void test_reset_position_from_a_sync_callback_stays_on_the_pulses()
{
    using Clock = umodular::clock::uClockClass;
    uint32_t sync_ticks[2] = {0, 0};
    for (bool restart : {false, true}) {
        setUp();
        restart_every_bar = restart;
        restarts = 0;
        Clock clock;
        callback_clock = &clock;
        clock.setOutputPPQN(Clock::PPQN_96);
        clock.setInputPPQN(Clock::PPQN_24);
        clock.setOnSync(Clock::PPQN_24, restart_at_bar_sync_24);
        clock.setStrictExternalMode(true);
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        clock.init();
        clock.start();
        uint32_t next_pulse = 100000;
        uint32_t next_tick = next_pulse + 300;
        // 8 bars at 100 bpm
        play_strict_pulses(clock, next_tick, next_pulse, 24 * 4 * 8, 25000, false);
        sync_ticks[restart] = sync_24_count;
        if (restart) {
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(6, restarts);
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(96, clock.sync_callbacks[0].tick);
        }
    }
    restart_every_bar = false;
    TEST_ASSERT_EQUAL_UINT32(sync_ticks[0], sync_ticks[1]);
}

// Where resetPosition() is called from. Everything a clock plays is recorded with its time and its
// position since the start, so a clock that resets has to play the same as one that never does.
enum PlayedBy { NOBODY, SYNC_24, SYNC_1, STEP_TRACK_0, STEP_TRACK_1, OUTPUT_TICK, OUTPUT_END };

struct Played {
    PlayedBy by;
    uint32_t time_us;
    uint32_t position;
};

static std::vector<Played> played;
static PlayedBy reset_from = NOBODY;
static uint32_t reset_ticks = 0; // gone by the resets until now

static void record_played(PlayedBy by, uint32_t position)
{
    played.push_back({by, fake_micros, reset_ticks + position});
    if (reset_from == by && callback_clock->tick == 384) {
        callback_clock->resetPosition();
        reset_ticks += 384;
        ++restarts;
    }
}

static void played_sync_24(uint32_t tick) { record_played(SYNC_24, tick * 4); }
static void played_sync_1(uint32_t tick) { record_played(SYNC_1, tick * 96); }
static void played_step(uint32_t step, uint8_t track) { record_played(track == 0 ? STEP_TRACK_0 : STEP_TRACK_1, step * 24); }
static void played_output(uint32_t tick) { record_played(OUTPUT_TICK, tick); }
static void played_output_end(uint32_t tick) { record_played(OUTPUT_END, tick); }

static void setup_played(umodular::clock::uClockClass &clock, PlayedBy from)
{
    using Clock = umodular::clock::uClockClass;
    setUp();
    played.clear();
    reset_from = from;
    reset_ticks = 0;
    restarts = 0;
    callback_clock = &clock;
    clock.setOnSync(Clock::PPQN_24, played_sync_24);
    clock.setOnSync(Clock::PPQN_1, played_sync_1);
    clock.setOnStep(played_step, 2);
    clock.setOnOutputPPQN(played_output);
    clock.setOnOutputPPQNEnd(played_output_end);
}

static void assert_played_the_same(const std::vector<Played> &expected)
{
    TEST_ASSERT_GREATER_THAN_UINT32(0, restarts);
    TEST_ASSERT_EQUAL_UINT32(expected.size(), played.size());
    for (size_t i = 0; i < played.size(); i++) {
        TEST_ASSERT_EQUAL(expected[i].by, played[i].by);
        TEST_ASSERT_EQUAL_UINT32(expected[i].time_us, played[i].time_us);
        TEST_ASSERT_EQUAL_UINT32(expected[i].position, played[i].position);
    }
}

// what was already played on the tick of the reset must not be played or counted again
static void test_reset_position_works_from_every_callback()
{
    using Clock = umodular::clock::uClockClass;
    static const int8_t early_first_step[] = {-6, 6};
    for (bool shuffle : {false, true}) {
        std::vector<Played> expected;
        for (PlayedBy from : {NOBODY, SYNC_24, SYNC_1, STEP_TRACK_0, STEP_TRACK_1, OUTPUT_TICK, OUTPUT_END}) {
            // the first step of the bar is played before it, there is no step to reset from
            if (shuffle && (from == STEP_TRACK_0 || from == STEP_TRACK_1))
                continue;
            Clock clock;
            setup_played(clock, from);
            for (uint8_t track = 0; shuffle && track < 2; track++) {
                clock.setShuffleTemplate(early_first_step, 2, track);
                clock.setShuffle(true, track);
            }
            clock.init();
            clock.start();
            for (int i = 0; i < 1000; i++) {
                fake_micros += 5208;
                clock.handleInternalClock();
            }
            if (from == NOBODY)
                expected = played;
            else
                assert_played_the_same(expected);
        }
    }
}

// after a tempo jump the phase lock works out the position from the pulses: it has to be the new one
static void test_reset_position_keeps_the_external_sync()
{
    using Clock = umodular::clock::uClockClass;
    for (bool strict : {false, true}) {
        for (uint32_t ppqn : {1u, 4u, 24u}) {
            for (uint32_t percent : {35u, 60u, 300u}) {
                // going back more than the reset itself, there is no such position anymore
                if (ppqn == 1 && percent == 300)
                    continue;
                for (uint32_t quarters : {5u, 7u, 8u, 9u, 10u, 11u}) {
                    std::vector<Played> expected;
                    for (PlayedBy from : {NOBODY, SYNC_24, OUTPUT_TICK}) {
                        Clock clock;
                        setup_played(clock, from);
                        clock.setInputPPQN(static_cast<Clock::PPQNResolution>(ppqn));
                        clock.setStrictExternalMode(strict);
                        clock.init();
                        clock.setClockMode(Clock::EXTERNAL_CLOCK);
                        clock.start();
                        uint32_t next_pulse = 100000;
                        uint32_t next_tick = next_pulse + 300;
                        uint32_t interval = 500000 / ppqn;
                        play_strict_pulses(clock, next_tick, next_pulse, quarters * ppqn, interval, false);
                        play_strict_pulses(clock, next_tick, next_pulse, 24 * ppqn,
                            interval * percent / 100, false);
                        if (from == NOBODY)
                            expected = played;
                        else
                            assert_played_the_same(expected);
                    }
                }
            }
        }
    }
}

static void test_reset_position_on_internal_clock_is_kept_by_the_external_one()
{
    using Clock = umodular::clock::uClockClass;
    std::vector<Played> expected;
    for (PlayedBy from : {NOBODY, SYNC_24, OUTPUT_TICK}) {
        Clock clock;
        setup_played(clock, from);
        clock.init();
        clock.start();
        for (int i = 0; i < 400; i++) {
            fake_micros += 5208;
            clock.handleInternalClock();
        }
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        uint32_t next_pulse = fake_micros + 3000;
        uint32_t next_tick = fake_micros + 5208;
        play_strict_pulses(clock, next_tick, next_pulse, 24 * 4, 41666, false);
        play_strict_pulses(clock, next_tick, next_pulse, 24 * 8, 10416, false);
        if (from == NOBODY)
            expected = played;
        else
            assert_played_the_same(expected);
    }
}

static void test_position_reset_preserves_callback_and_step_alignment()
{
    using Clock = umodular::clock::uClockClass;
    for (int ppqn : {1, 2, 4, 8, 12, 16, 24}) {
        Clock clock;
        callback_clock = &clock;
        clock.setOutputPPQN(Clock::PPQN_96);
        clock.setInputPPQN(static_cast<Clock::PPQNResolution>(ppqn));
        clock.setOnSync(Clock::PPQN_24, record_sync_24);
        clock.setOnStep(record_step);
        clock.setExtIntervalBuffer(1);
        clock.init();
        clock.syncInternalClockToBeat(0);
        clock.setStrictExternalMode(true);
        clock.setClockMode(Clock::EXTERNAL_CLOCK);
        clock.start();
        for (uint32_t position : {4608u, 4608u, 6144u, 0u}) {
            const auto state = clock.clock_state;
            const float tempo = clock.getTempo();
            clock.tracks[0].shuffle.current_shff_valid = true;
            clock.ext_interval_buffer[0] = 12345;
            clock.internal_phase_correction_remaining_us = 100;
            sync_24_ticks.clear(); fired_steps.clear();
            TEST_ASSERT_TRUE(clock.resetCountersToPosition(position));
            TEST_ASSERT_EQUAL(state, clock.clock_state);
            TEST_ASSERT_EQUAL(Clock::EXTERNAL_CLOCK, clock.clock_mode);
            TEST_ASSERT_EQUAL_FLOAT(tempo, clock.getTempo());
            TEST_ASSERT_TRUE(sync_24_ticks.empty() && fired_steps.empty());
            TEST_ASSERT_FALSE(clock.tracks[0].shuffle.current_shff_valid);
            TEST_ASSERT_EQUAL_UINT32(0, clock.ext_interval_buffer[0]);
            TEST_ASSERT_EQUAL_INT(0, clock.internal_phase_correction_remaining_us);
            TEST_ASSERT_EQUAL_UINT32(position, clock.tick);
            TEST_ASSERT_EQUAL_UINT32(position / (96 / ppqn), clock.int_clock_tick);
            TEST_ASSERT_EQUAL_UINT32(clock.int_clock_tick, clock.ext_clock_tick);
            TEST_ASSERT_EQUAL_UINT32(position / 24, clock.tracks[0].step_counter);
            TEST_ASSERT_EQUAL_UINT32(position / 4, clock.sync_callbacks[0].tick);
            TEST_ASSERT_EQUAL_UINT32(0, clock.getExternalTicksRemaining());
            sync_24_ticks.clear(); fired_steps.clear();
            fake_micros += 500000 / ppqn;
            clock.clockMeAt(fake_micros);
            run_until_tick(clock, position + 96 / ppqn);
            TEST_ASSERT_FALSE(sync_24_ticks.empty());
            TEST_ASSERT_FALSE(fired_steps.empty());
            TEST_ASSERT_EQUAL_UINT32(position / 4, sync_24_ticks.front());
            TEST_ASSERT_EQUAL_UINT32(position / 24, fired_steps.front());
        }
        clock.resetCounters();
        TEST_ASSERT_EQUAL_UINT32(0, clock.tick);
        TEST_ASSERT_EQUAL_UINT32(0, clock.sync_callbacks[0].tick);
    }
}

static void test_position_reset_validates_references_and_tracks_fractional_phase()
{
    using Clock = umodular::clock::uClockClass;
    Clock clock;
    TEST_ASSERT_FALSE(clock.resetCountersToPosition(101));
    TEST_ASSERT_EQUAL_UINT32(0, clock.tick);
    clock.setOutputPPQN(Clock::PPQN_96);
    clock.setInputPPQN(Clock::PPQN_24);
    clock.setOnSync(Clock::PPQN_24, record_sync_24);
    clock.setOnStep(record_step);
    clock.init();
    TEST_ASSERT_TRUE(clock.resetCountersToPosition(101));
    TEST_ASSERT_EQUAL_UINT32(26, clock.int_clock_tick);
    TEST_ASSERT_EQUAL_UINT32(1, clock.mod_clock_counter);
    TEST_ASSERT_EQUAL_UINT32(26, clock.sync_callbacks[0].tick);
    TEST_ASSERT_EQUAL_UINT32(1, clock.sync_callbacks[0].mod_counter);
    TEST_ASSERT_EQUAL_UINT32(5, clock.tracks[0].step_counter);
    TEST_ASSERT_EQUAL_UINT32(5, clock.tracks[0].mod_step_counter);
    TEST_ASSERT_EQUAL(Clock::INTERNAL_CLOCK, clock.clock_mode);
    TEST_ASSERT_EQUAL(Clock::STOPPED, clock.clock_state);
    clock.start();
    clock.pause();
    const auto paused = clock.clock_state;
    TEST_ASSERT_TRUE(clock.resetCountersToPosition(101));
    TEST_ASSERT_EQUAL(paused, clock.clock_state);
    clock.mod_clock_ref = 0;
    TEST_ASSERT_FALSE(clock.resetCountersToPosition(0));
    TEST_ASSERT_EQUAL_UINT32(101, clock.tick);
    clock.mod_clock_ref = 4;
    clock.mod_step_ref = 0;
    TEST_ASSERT_FALSE(clock.resetCountersToPosition(0));
    TEST_ASSERT_EQUAL_UINT32(101, clock.tick);
    clock.mod_step_ref = 24;
    clock.sync_callbacks[0].sync_ref = 0;
    TEST_ASSERT_FALSE(clock.resetCountersToPosition(0));
    TEST_ASSERT_EQUAL_UINT32(101, clock.tick);
}

// ─── software timer ───────────────────────────────────────────────────────────
// These drive the software timer (platforms/software.h) the way a host's loop() does, through
// the global uClock, with a fixed tick interval so the expected times are easy to check.

extern void softwareTimerHandler(uint32_t micros_time);
extern void setTimer(uint32_t us_interval);

#ifndef UCLOCK_SOFTWARE_MAX_CATCH_UP
    #define UCLOCK_SOFTWARE_MAX_CATCH_UP 64     // software.h's default
#endif

static const uint32_t SW_INTERVAL = 1000;
static std::vector<uint32_t> sw_due_times;

static void record_sw_tick(uint32_t)
{
    sw_due_times.push_back(uClock.getTickDueMicros());
}

static void start_software_clock()
{
    sw_due_times.clear();
    fake_micros = 0;
    uClock.setOnOutputPPQN(record_sw_tick);
    uClock.init();
    setTimer(SW_INTERVAL);
    uClock.clock_state = umodular::clock::uClockClass::STARTED;
}

// polled late every time (every 1.5 intervals): the ticks must still keep time
static void test_software_timer_keeps_time_when_polled_late()
{
    start_software_clock();
    for (fake_micros = 1500; fake_micros <= 60000; fake_micros += 1500)
        softwareTimerHandler(fake_micros);

    TEST_ASSERT_EQUAL_UINT32(60, sw_due_times.size());
    for (size_t i = 0; i < sw_due_times.size(); i++)
        TEST_ASSERT_EQUAL_UINT32((i + 1) * SW_INTERVAL, sw_due_times[i]);
}

// after a short gap, one call fires every tick that came due, each with its own due time
static void test_software_timer_catches_up_after_a_gap()
{
    start_software_clock();
    softwareTimerHandler(1000);
    softwareTimerHandler(10500);

    TEST_ASSERT_EQUAL_UINT32(10, sw_due_times.size());
    TEST_ASSERT_EQUAL_UINT32(10000, sw_due_times.back());
}

// after a long stall (laptop asleep, tab in the background) it starts again from now, rather
// than firing a huge burst of old ticks
static void test_software_timer_resyncs_after_a_long_stall()
{
    start_software_clock();
    softwareTimerHandler(1000);
    softwareTimerHandler(10000000);

    TEST_ASSERT_TRUE(sw_due_times.size() <= UCLOCK_SOFTWARE_MAX_CATCH_UP + 1);
    const size_t before = sw_due_times.size();
    softwareTimerHandler(10000000 + SW_INTERVAL);
    TEST_ASSERT_EQUAL_UINT32(before + 1, sw_due_times.size());
    TEST_ASSERT_EQUAL_UINT32(10000000 + SW_INTERVAL, sw_due_times.back());
}

// run(now + lookahead) works ticks out early, and says when each one is really due
static void test_software_timer_looks_ahead()
{
    start_software_clock();
    fake_micros = 5000;
    uClock.run(fake_micros + 3000);

    TEST_ASSERT_EQUAL_UINT32(8, sw_due_times.size());
    TEST_ASSERT_EQUAL_UINT32(8000, sw_due_times.back());
    TEST_ASSERT_TRUE(sw_due_times.back() > fake_micros);
}

// a tempo change applies from the next tick, without losing or repeating one
static void test_software_timer_tempo_change_keeps_counting_from_the_last_tick()
{
    start_software_clock();
    softwareTimerHandler(3000);
    setTimer(2000);
    softwareTimerHandler(9000);

    TEST_ASSERT_EQUAL_UINT32(6, sw_due_times.size());
    TEST_ASSERT_EQUAL_UINT32(5000, sw_due_times[3]);
    TEST_ASSERT_EQUAL_UINT32(9000, sw_due_times[5]);
}

// starting the clock a while after init() doesn't fire the ticks "due" in between
static void test_software_timer_starts_counting_at_start()
{
    start_software_clock();
    uClock.clock_state = umodular::clock::uClockClass::STOPPED;
    fake_micros = 50000;
    uClock.start();
    softwareTimerHandler(50500);
    TEST_ASSERT_EQUAL_UINT32(0, sw_due_times.size());
    softwareTimerHandler(51000);
    TEST_ASSERT_EQUAL_UINT32(1, sw_due_times.size());
    TEST_ASSERT_EQUAL_UINT32(51000, sw_due_times[0]);
}

// the ticks played ahead of time are heard when they are due, the beat is compared to that
static void test_beat_sync_uses_the_time_ticks_are_heard()
{
    start_software_clock();
    uClock.setTempo(120);
    uClock.start();
    uint32_t interval = uclock_us_interval;
    for (fake_micros = 0; fake_micros < interval * 97; fake_micros += 1000)
        uClock.run(fake_micros + 20000);
    // tick 96 is due now, and it was worked out 20ms ago
    fake_micros = interval * 97;
    TEST_ASSERT_TRUE(uClock.syncInternalClockToBeat(fake_micros));
    TEST_ASSERT_EQUAL_INT32(0, uClock.getInternalPhaseCorrectionUs());
    uClock.stop();
}

// a tick played by a pulse is due when the pulse arrived, not at the last tick of the timer
static void test_software_timer_due_time_of_ticks_played_by_a_pulse()
{
    using Clock = umodular::clock::uClockClass;
    for (bool strict : {false, true}) {
        start_software_clock();
        uClock.setTempo(120);
        uClock.setStrictExternalMode(strict);
        uClock.setClockMode(Clock::EXTERNAL_CLOCK);
        fake_micros = 100000;
        uClock.start();
        uint32_t pulse = 0;
        for (uint32_t i = 0; i < 48; i++) {
            pulse = 150000 + i * 20833 + (i % 3) * 1000;
            while (fake_micros + 100 < pulse) {
                fake_micros += 100;
                uClock.run();
            }
            fake_micros = pulse + 40;
            size_t played = sw_due_times.size();
            uClock.clockMeAt(pulse);
            // on non-strict mode only the first pulse is sure to play a tick
            if (strict || i == 0)
                TEST_ASSERT_EQUAL_UINT32(played + 1, sw_due_times.size());
            if (sw_due_times.size() > played)
                TEST_ASSERT_EQUAL_UINT32(pulse, sw_due_times.back());
        }
        uClock.stop();
        uClock.setStrictExternalMode(false);
        uClock.setClockMode(Clock::INTERNAL_CLOCK);
    }
}

int main(int, char **)
{
    UNITY_BEGIN();
    RUN_TEST(test_reset_position_from_a_sync_callback_stays_on_the_pulses);
    RUN_TEST(test_reset_position_works_from_every_callback);
    RUN_TEST(test_reset_position_keeps_the_external_sync);
    RUN_TEST(test_reset_position_on_internal_clock_is_kept_by_the_external_one);
    RUN_TEST(test_position_reset_preserves_callback_and_step_alignment);
    RUN_TEST(test_position_reset_validates_references_and_tracks_fractional_phase);
    RUN_TEST(test_sync_callback_growth_preserves_existing_entries);
    RUN_TEST(test_default_external_sync_plays_each_step_once_and_in_phase);
    RUN_TEST(test_default_external_sync_does_not_depend_on_display_buffer);
    RUN_TEST(test_default_external_sync_does_not_retrigger_when_clock_stops_on_a_beat);
    RUN_TEST(test_default_external_sync_never_repeats_a_step_at_start);
    RUN_TEST(test_default_external_sync_does_not_repeat_a_step_when_the_clock_slows_down);
    RUN_TEST(test_default_external_sync_does_not_repeat_a_step_after_a_lost_pulse);
    RUN_TEST(test_default_external_sync_first_ticks_wait_for_their_pulse);
    RUN_TEST(test_default_external_continue_goes_on_from_the_same_step);
    RUN_TEST(test_live_switch_to_external_goes_on_from_the_same_step);
    RUN_TEST(test_strict_mode_ticks_are_evenly_spaced);
    RUN_TEST(test_strict_mode_resumes_at_the_last_tempo_after_a_stop);
    RUN_TEST(test_strict_mode_follows_a_much_slower_clock);
    RUN_TEST(test_strict_mode_plays_a_pulse_received_while_busy);
    RUN_TEST(test_leaving_strict_mode_gives_the_timer_back_to_the_tempo);
    RUN_TEST(test_external_tempo_reads_without_an_interval_buffer);
    RUN_TEST(test_interval_buffer_smooths_tempo_and_checks_its_size);
    RUN_TEST(test_ppqn_change_keeps_position_on_long_runs);
    RUN_TEST(test_midi_song_position_continues_from_the_given_step);
    RUN_TEST(test_raising_output_ppqn_while_playing_keeps_steps_running);
    RUN_TEST(test_shuffle_template_is_accepted_before_init);
    RUN_TEST(test_old_stopped_spelling_still_compiles);
    RUN_TEST(test_reduced_ppqn_recovers_counters_above_new_references);
    RUN_TEST(test_output_tick_end_runs_after_sync_and_step_callbacks);
    RUN_TEST(test_strict_external_clock_allows_only_one_output_group_per_pulse);
    RUN_TEST(test_back_to_back_external_pulses_preserve_both_output_groups);
    RUN_TEST(test_strict_external_ppqn_4_pulse_authorizes_quarter_group);
    RUN_TEST(test_strict_external_ppqn_16_pulse_authorizes_six_output_ticks);
    RUN_TEST(test_strict_external_ppqn_1_pulse_authorizes_full_quarter);
    RUN_TEST(test_live_switch_to_ppqn_1_external_clock_keeps_timer_progressing);
    RUN_TEST(test_late_ppqn_1_pulse_does_not_burst_pending_ticks);
    RUN_TEST(test_reentering_external_mode_discards_stale_authorization);
    RUN_TEST(test_reentrant_internal_callback_does_not_advance_twice);
    RUN_TEST(test_external_tempo_ignores_short_startup_interval);
    RUN_TEST(test_timestamped_external_pulses_ignore_delivery_latency);
    RUN_TEST(test_ppqn_1_tempo_tracks_each_new_interval);
    RUN_TEST(test_ppqn_1_phase_slew_aligns_next_quarter_boundary);
    RUN_TEST(test_internal_beat_sync_slews_without_changing_tick_sequence);
    RUN_TEST(test_internal_beat_sync_accepts_a_beat_older_than_the_last_tick);
    RUN_TEST(test_early_external_pulse_catches_up_without_skipping_callbacks);
    RUN_TEST(test_external_clock_resumes_after_dropout_without_resetting_position);
    RUN_TEST(test_external_tempo_changes_do_not_duplicate_or_skip_sync_ticks);
    RUN_TEST(test_external_continue_preserves_position_and_start_rewinds);
    RUN_TEST(test_mid_cycle_shuffle_activation_does_not_add_a_step);
    RUN_TEST(test_shuffle_length_is_next_offset_minus_current_offset);
    RUN_TEST(test_shuffle_offset_wraps_at_template_size);
    RUN_TEST(test_live_shuffle_update_preserves_latched_step);
    RUN_TEST(test_shuffle_plays_each_step_in_its_place_from_the_start);
    RUN_TEST(test_shuffle_offsets_that_overlap_keep_the_rate);
    RUN_TEST(test_shuffle_can_be_switched_at_any_tick);
    RUN_TEST(test_shuffle_stays_in_place_after_the_position_changes);
    RUN_TEST(test_shuffle_template_does_not_depend_on_the_setup_order);
    RUN_TEST(test_shuffle_length_fits_high_resolutions);
    RUN_TEST(test_step_callback_can_be_set_while_playing);
    RUN_TEST(test_step_callback_can_be_replaced);
    RUN_TEST(test_software_timer_keeps_time_when_polled_late);
    RUN_TEST(test_software_timer_catches_up_after_a_gap);
    RUN_TEST(test_software_timer_resyncs_after_a_long_stall);
    RUN_TEST(test_software_timer_looks_ahead);
    RUN_TEST(test_software_timer_tempo_change_keeps_counting_from_the_last_tick);
    RUN_TEST(test_software_timer_starts_counting_at_start);
    RUN_TEST(test_beat_sync_uses_the_time_ticks_are_heard);
    RUN_TEST(test_software_timer_due_time_of_ticks_played_by_a_pulse);
    RUN_TEST(test_changing_output_ppqn_keeps_tempo_and_never_repeats_a_step);
    RUN_TEST(test_changing_output_ppqn_in_strict_mode_keeps_the_pulses_in_place);
    RUN_TEST(test_resolutions_have_to_divide_the_output_one);
    RUN_TEST(test_changing_input_ppqn_while_playing_keeps_tempo_and_position);
    RUN_TEST(test_back_to_internal_clock_while_waiting_for_the_external_one);
    RUN_TEST(test_tempo_set_before_init_is_used_with_external_clock);
    RUN_TEST(test_trace_freezes_after_first_anomaly);
    return UNITY_END();
}