/*!
 *  @file       uClock.cpp
 *  Project     BPM clock generator for Arduino
 *  @brief      A Library to implement BPM clock tick calls using hardware interruption. Supported and tested on AVR boards(ATmega168/328, ATmega16u4/32u4 and ATmega2560) and ARM boards(RPI2040, Teensy, Seedstudio XIAO M0 and ESP32)
 *  @version    2.4.0
 *  @author     Romulo Silva
 *  @date       10/06/2017
 *  @license    MIT - (c) 2025 - Romulo Silva - contact@midilab.co
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */
#include "uClock.h"

//
// Compile time selection of Platform implementation of timer setup/control/handler
//
#if !defined(USE_UCLOCK_SOFTWARE_TIMER)
    //
    // General Arduino AVRs port
    //
    #if defined(ARDUINO_ARCH_AVR)
        #include "platforms/avr.h"
        #define UCLOCK_PLATFORM_FOUND
    #endif
    //
    // Teensyduino ARMs port
    //
    #if defined(TEENSYDUINO)
        #include "platforms/teensy.h"
        #define UCLOCK_PLATFORM_FOUND
    #endif
    //
    // Seedstudio XIAO M0 port
    //
    #if defined(SEEED_XIAO_M0)
        #include "platforms/samd.h"
        #define UCLOCK_PLATFORM_FOUND
    #endif
    //
    // ESP32 family
    //
    #if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
        #include "platforms/esp32.h"
        #define UCLOCK_PLATFORM_FOUND
    #endif
    //
    // STM32XX family
    //
    #if defined(ARDUINO_ARCH_STM32)
        #include "platforms/stm32.h"
        #define UCLOCK_PLATFORM_FOUND
    #endif
    //
    // RP2040 and RP2350 (Raspberry Pico and Pico 2) family
    //
    #if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350)
        #include "platforms/rp2040.h"
        #define UCLOCK_PLATFORM_FOUND
    #endif
#endif

//
// Software Timer for generic, board-agnostic, not-accurate, no-interrupt, software-only port
// No hardware timer support? fallback to USE_UCLOCK_SOFTWARE_TIMER
//
#if !defined(UCLOCK_PLATFORM_FOUND)
    #pragma message ("NOTE: uClock is using the 'software timer' approach instead of specific board interrupted support, because board is not supported or because of USE_UCLOCK_SOFTWARE_TIMER build flag. Remember to call uClock.run() inside your loop().")
    #include "platforms/software.h"
    #if !defined(USE_UCLOCK_SOFTWARE_TIMER)
        #define USE_UCLOCK_SOFTWARE_TIMER
    #endif
#endif

#if !defined(UCLOCK_HAS_PLATFORM_EXTERNAL_CLOCK_TIMESTAMP)
    static inline uint32_t uclockPlatformExternalClockTimestamp()
    {
        return micros();
    }

    static inline uint32_t uclockPlatformExternalClockIntervalUs(
        uint32_t previous_timestamp, uint32_t current_timestamp)
    {
        return current_timestamp - previous_timestamp;
    }

    // same clock as observed_at_us, no need to measure each interval twice
    #if !defined(UCLOCK_EXTERNAL_CLOCK_USE_MICROS)
        #define UCLOCK_EXTERNAL_CLOCK_USE_MICROS
    #endif
#endif

//
// Platform specific timer handler/setup/control wrappers
//
// global timer counter
volatile uint32_t _millis = 0;

// called each tick genarated from platform specific timer
void uClockHandler()
{
    _millis = millis();
    uClock.handleInternalClock();
}

// initTimer(uint32_t us_interval) and setTimer(uint32_t us_interval)
// are defined at platform specific code and are platform dependent
void uClockInitTimer()
{
    // initialize at 120bpm as default
    initTimer(uClock.bpmToMicroSeconds(120.00));
}

void uClockSetTimerTempo(float bpm)
{
    setTimer(uClock.bpmToMicroSeconds(bpm));
}

namespace umodular { namespace clock {

static inline uint32_t clock_diff(uint32_t old_clock, uint32_t new_clock)
{
    // it is right when micros() overflows too
    return new_clock - old_clock;
}

// see uClock.h, installed by the setters of each optional feature
void (*uClockClass::step_seq_hook)(uClockClass &clock) = nullptr;
bool (*uClockClass::shuffle_hook)(uClockClass &clock, uint8_t track) = nullptr;
void (*uClockClass::sync_hook)(uClockClass &clock) = nullptr;
bool (*uClockClass::strict_tick_hook)(uClockClass &clock) = nullptr;
void (*uClockClass::strict_pulse_hook)(uClockClass &clock) = nullptr;
void (*uClockClass::phase_slew_hook)(uClockClass &clock) = nullptr;
uint32_t (*uClockClass::ext_average_hook)(uClockClass &clock) = nullptr;

uint32_t uClockClass::last_internal_tick_us = 0;
int32_t uClockClass::internal_phase_correction_us = 0;
int32_t uClockClass::internal_phase_correction_remaining_us = 0;
uint16_t uClockClass::internal_phase_slew_ticks_remaining = 0;
bool uClockClass::internal_phase_timer_adjusted = false;
uint32_t uClockClass::ext_clock_timestamp = 0;
bool uClockClass::ext_clock_timestamp_valid = false;
uint32_t uClockClass::strict_interval_us = 0;
uint32_t uClockClass::strict_timer_us = 0;
bool uClockClass::strict_on_pulse = false;
bool uClockClass::strict_skipped = false;
bool uClockClass::strict_aligned = false;
bool uClockClass::strict_correcting = false;

uClockClass::uClockClass()
{
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
    // the setters use ATOMIC(_mutex), and apps call them before init();
    // create it before any of them can run, initTimer() keeps it if set
    _mutex = xSemaphoreCreateMutex();
#endif
    resetCounters();
}

uClockClass::~uClockClass()
{
    // no hook, nothing was allocated
    if (sync_hook)
        delete[] sync_callbacks;

    if (ext_average_hook)
        delete[] ext_interval_buffer;

    if (step_seq_hook)
        delete[] tracks;

    #ifdef UCLOCK_ENABLE_TRACE
        delete[] trace_events;
    #endif
}

void uClockClass::init()
{
    // initialize reference data
    calculateReferencedata();
    // initialize hardware timer
    uClockInitTimer();
    // first interval calculus, setTempo() does nothing on external clock mode
    uClockSetTimerTempo(tempo);
}

void uClockClass::handleInternalClock()
{
    // for debug usage while developing any application under uClock
    ++int_overflow_counter;

    if (int_overflow_counter > 1) {
        #ifdef UCLOCK_ENABLE_TRACE
            traceEvent(TRACE_INTERNAL_REENTRY, UINT8_MAX, 0, 0, 0, -1, int_overflow_counter);
        #endif
        --int_overflow_counter;
        return;
    }

    if (clock_state <= STARTING) { // STOPPED=0, PAUSED=1, STARTING=2, SYNCING=3, STARTED=4
        --int_overflow_counter;
        return;
    }

    if (strict_tick_hook && !strict_tick_hook(*this)) {
        --int_overflow_counter;
        if (strictPulseWaiting())
            handleInternalClock();
        return;
    }

    uint32_t tick_us = getTickDueMicros();

    // tick phase lock and external tempo match for EXTERNAL_CLOCK mode
    if (clock_mode == EXTERNAL_CLOCK && !strict_external_mode) {
        int32_t phase_error = (int32_t)(int_clock_tick - ext_clock_tick);

        // Tick Phase-lock
        // at the start of a pulse group 0 (just before its pulse) or -1 (just after) is in phase
        bool group_start = mod_clock_counter == 0 || mod_clock_counter >= mod_clock_ref;

        // tempo is still unknown: don't play ahead of the pulses, going back to fix it plays
        // the same steps again. The next pulse plays this tick
        if (clock_state == SYNCING && group_start && phase_error >= 0) {
            tick_on_pulse = true;
            --int_overflow_counter;
            return;
        }

        // time since the last pulse, read before micros(): a new one can arrive in between
        uint32_t sync_interval = 0;
        if (group_start) {
            uint32_t last_pulse_us = ext_clock_us;
            sync_interval = clock_diff(last_pulse_us, micros());
        }

        // one pulse ahead is for the tempo correction below, going back repeats steps
        if (group_start && (phase_error > 1 || phase_error < -1)) {

            #ifdef UCLOCK_ENABLE_TRACE
                if (!trace_phase_error_active) {
                    traceEvent(TRACE_PHASE_ERROR, UINT8_MAX, 0, 0, 0, -1,
                            phase_error);
                    trace_phase_error_active = true;
                }
            #endif

            // Lock once per pulse, on the pulse that opens a quarter (or
            // phase_lock_quarters of them): pulse n starts tick (n-1) * mod_clock_ref.
            // A pulse older than one interval means the clock went away, not that we drifted
            if ((int32_t)ext_clock_tick > 0 && ext_clock_tick != phase_locked_tick
                && sync_interval < last_accepted_external_interval
                && ((ext_clock_tick - 1) * mod_clock_ref) % ((uint32_t)output_ppqn * phase_lock_quarters) == 0) {
                #ifdef UCLOCK_ENABLE_TRACE
                    traceEvent(TRACE_PHASE_LOCK, UINT8_MAX, 0, 0, 0, -1,
                           phase_error);
                    trace_phase_error_active = false;
                #endif
                phase_locked_tick = ext_clock_tick;
                alignCounters((ext_clock_tick - 1) * mod_clock_ref);
            }
        } else {
            #ifdef UCLOCK_ENABLE_TRACE
                trace_phase_error_active = false;
            #endif
        }

        // once per input pulse group, before int_clock_tick advances
        if (last_accepted_external_interval > 0 && group_start) {
            uint32_t counter = last_accepted_external_interval;
            // again, the lock may have moved it. Signed: the external tick is below 0 if it was
            // still before the position that resetPosition() made 0
            phase_error = (int32_t)(int_clock_tick - ext_clock_tick);

            // phase-multiplier interval
            if (phase_error < 0) {
                counter -= (sync_interval * PHASE_FACTOR) >> 8;
            } else if (counter > sync_interval) {
                uint32_t ahead = counter - sync_interval;
                if (phase_error > 0)
                    ahead += counter;
                counter += (ahead * PHASE_FACTOR) >> 8;
            }

            float external_tempo = constrainBpm(freqToBpm(counter));
            if (external_tempo != tempo) {
                #ifdef UCLOCK_ENABLE_TRACE
                    traceEvent(TRACE_TEMPO_CHANGE, UINT8_MAX, 0, 0, 0, -1,
                            (int32_t)(external_tempo * 1000.0f));
                #endif
                tempo = external_tempo;
                uClockSetTimerTempo(tempo);
            }
        }
    }

    // main input clock counter control
    if (mod_clock_counter >= mod_clock_ref)
        mod_clock_counter = 0;
    // process internal clock signal
    // int_clock_tick is the internal clock reference. mainly used for external clock phase lock
    if (mod_clock_counter == 0)
        ++int_clock_tick;
    ++mod_clock_counter;

    // sync callbacks
    if (sync_hook)
        sync_hook(*this);

    // StepSeq extension: step callback to support 16th old school style sequencers
    // with builtin shuffle - process onStepCallback()
    if (step_seq_hook && tracks)
        step_seq_hook(*this);

    // main PPQNCallback
    if (onOutputPPQNCallback)
        onOutputPPQNCallback(tick);

    if (onOutputPPQNEndCallback)
        onOutputPPQNEndCallback(tick);

    // internal ticking
    last_internal_tick_us = tick_us;
    ++tick;

    if (strict_tick_hook && clock_mode == EXTERNAL_CLOCK && strict_external_mode &&
        external_ticks_remaining > 0) {
        ATOMIC(--external_ticks_remaining)
    }

    // syncInternalClockToBeat() correction
    if (phase_slew_hook && clock_mode == INTERNAL_CLOCK)
        phase_slew_hook(*this);

    // for debug usage while developing any application under uClock
    --int_overflow_counter;

    if (strict_tick_hook && strictPulseWaiting())
        handleInternalClock();
}

void uClockClass::handleExternalClock()
{
    handleExternalClock(micros(), uclockPlatformExternalClockTimestamp(), true);
}

void uClockClass::handleExternalClock(uint32_t observed_at_us,
                                      uint32_t platform_timestamp,
                                      bool platform_timestamp_valid)
{
    static uint8_t start_sync_counter = 0;
    #if defined(UCLOCK_ENABLE_TRACE) && defined(UCLOCK_TRACE_EXTERNAL_CLOCK_TIMING)
        int32_t external_timing_delta = 0;
        bool external_timing_delta_valid = false;
    #endif

    // for debug usage while developing any application under uClock
    ++ext_overflow_counter;

    #ifdef UCLOCK_ENABLE_TRACE
        if (ext_overflow_counter > 1)
            traceEvent(TRACE_EXTERNAL_REENTRY, UINT8_MAX, 0, 0, 0, -1, ext_overflow_counter);
    #endif

    // calculate and store ext_interval
    if (ext_clock_us > 0) {
        uint32_t wall_interval = clock_diff(ext_clock_us, observed_at_us);
        uint32_t platform_interval = wall_interval;
        if (ext_clock_timestamp_valid && platform_timestamp_valid) {
            platform_interval = uclockPlatformExternalClockIntervalUs(
                ext_clock_timestamp, platform_timestamp);
        }
        #if defined(UCLOCK_ENABLE_TRACE) && defined(UCLOCK_TRACE_EXTERNAL_CLOCK_TIMING)
            external_timing_delta = (int32_t)wall_interval - (int32_t)platform_interval;
            external_timing_delta_valid = ext_clock_timestamp_valid &&
                platform_timestamp_valid;
        #endif
        #if defined(UCLOCK_EXTERNAL_CLOCK_USE_MICROS)
            ext_interval = wall_interval;
        #else
        ext_interval = ext_clock_timestamp_valid && platform_timestamp_valid &&
            wall_interval <= getExternalClockStallTimeout()
            ? platform_interval
            : wall_interval;
        #endif
    }
    ext_clock_us = observed_at_us;
    ext_clock_timestamp = platform_timestamp;
    ext_clock_timestamp_valid = platform_timestamp_valid;

    // external clock tick me!
    ext_clock_tick++;

    #ifdef UCLOCK_ENABLE_TRACE
        traceEvent(TRACE_EXTERNAL_PULSE, UINT8_MAX, 0, 0, 0, -1, ext_interval);
        #if defined(UCLOCK_TRACE_EXTERNAL_CLOCK_TIMING)
            if (external_timing_delta_valid)
                traceEvent(TRACE_EXTERNAL_TIMING_DELTA, UINT8_MAX, 0, 0, 0, -1,
                        external_timing_delta);
        #endif
    #endif

    if (strict_pulse_hook && strict_external_mode &&
        (clock_state == STARTING || clock_state == SYNCING || clock_state == STARTED)) {
        strict_pulse_hook(*this);
        --ext_overflow_counter;
        return;
    }

    acceptExternalInterval(ext_interval);

    switch (clock_state) {
        case STARTING:
            clock_state = SYNCING;
            start_sync_counter = MINIMUM_SYNC_COUNTER;
            tick_on_pulse = true;
            // go on from the current position: this pulse opens the next group
            ext_clock_tick = int_clock_tick + 1;
            break;
        case SYNCING:
            if (--start_sync_counter == 0) {
                int32_t phase_error = (int32_t)(int_clock_tick - ext_clock_tick);
                if (phase_error > 1 || phase_error < -1)
                    alignCounters((ext_clock_tick - 1) * mod_clock_ref);
                clock_state = STARTED;
            }
            break;
        default:
            break;
    }

    // for debug usage while developing any application under uClock
    --ext_overflow_counter;
}

void uClockClass::clockMe()
{
    ATOMIC(handleExternalClock())
    runTickOnPulse();
}

void uClockClass::clockMeAt(uint32_t observed_at_us)
{
    ATOMIC(handleExternalClock(observed_at_us, 0, false))
    runTickOnPulse();
}

// user callbacks must not run while ATOMIC is held
void uClockClass::runTickOnPulse()
{
    if (!tick_on_pulse)
        return;
    tick_on_pulse = false;
    #if defined(USE_UCLOCK_SOFTWARE_TIMER)
        // strict mode does it by itself, the tick may have to wait for a running one
        if (!strict_external_mode)
            softwareTimerSetTickDue(ext_clock_us);
    #endif
    #if defined(UCLOCK_HAS_PLATFORM_TICK_NOW)
        uclockPlatformTickNow();
    #else
        handleInternalClock();
    #endif
}

// tempo source for non-strict external sync. Drops USB bursts, and one long gap
// is a clock dropout, not a new tempo, unless the next pulse confirms it.
void uClockClass::acceptExternalInterval(uint32_t interval)
{
    if (interval < 60000000UL / input_ppqn / MAX_BPM)
        return;
    if (last_accepted_external_interval > 0 && !external_gap &&
        interval > last_accepted_external_interval * 4) {
        external_gap = true;
        return;
    }
    external_gap = false;
    last_accepted_external_interval = interval;
    // getTempo() smooth reads only, doesn't affect sync
    if (ext_average_hook && ext_interval_buffer != nullptr) {
        ext_interval_buffer[ext_interval_idx] = interval;
        if (++ext_interval_idx >= ext_interval_buffer_size)
            ext_interval_idx = 0;
    }
}

// place every counter as if the clock had just played up to output_tick:
// step_counter and callback ticks hold the next one to fire
void uClockClass::alignCounters(uint32_t output_tick)
{
    alignClock(output_tick);
    for (uint8_t track = 0; step_seq_hook && track < track_slots_size; track++)
        tracks[track].step_counter = (output_tick + mod_step_ref - 1) / mod_step_ref;
}

// the same, but the next step to play doesn't change
void uClockClass::alignClock(uint32_t output_tick)
{
    tick = output_tick;
    mod_clock_counter = output_tick % mod_clock_ref;
    int_clock_tick = (output_tick + mod_clock_ref - 1) / mod_clock_ref;
    for (uint8_t i = 0; sync_hook && i < sync_callback_size; i++) {
        sync_callbacks[i].mod_counter = output_tick % sync_callbacks[i].sync_ref;
        sync_callbacks[i].tick = (output_tick + sync_callbacks[i].sync_ref - 1) / sync_callbacks[i].sync_ref;
    }
    for (uint8_t track = 0; step_seq_hook && track < track_slots_size; track++) {
        tracks[track].mod_step_counter = output_tick % mod_step_ref;
        tracks[track].shuffle.current_shff_valid = false;
    }
}

// a pulse received while a tick was being processed can't play its own tick,
// it is played as soon as the running one ends
bool uClockClass::strictPulseWaiting()
{
    // changed by the interrupt of the external clock
    return *(volatile bool *)&strict_on_pulse && int_overflow_counter == 0;
}

// strict mode owns the timer: each pulse plays its own tick, and the timer plays the
// ones up to the next pulse. True if there is a tick to play now
bool uClockClass::strictTick()
{
    if (clock_mode != EXTERNAL_CLOCK || !strict_external_mode) {
        strict_on_pulse = false;
        // back from strict mode, the timer follows the tempo again
        if (strict_timer_us > 0) {
            strict_timer_us = 0;
            uClockSetTimerTempo(tempo);
        }
        return true;
    }

    uint32_t interval = strict_interval_us;
    bool due;
    if (strict_on_pulse) {
        strict_on_pulse = false;
        strict_skipped = false;
        strict_aligned = false;
        #if defined(USE_UCLOCK_SOFTWARE_TIMER)
            softwareTimerSetTickDue(ext_clock_us);
        #endif
        due = external_ticks_remaining > 0;
        // some timers only load a new interval at their next tick, don't lose a correction
        if (strict_correcting)
            return due;
    } else {
        due = strictTickDue();
        // the first timer tick should be one interval after the pulse. If it is not, make
        // only one interval shorter or longer, and the next ticks are evenly spaced
        if (strict_correcting) {
            strict_correcting = false;
            strict_aligned = true;
        } else if (due && !strict_aligned && external_ticks_remaining < mod_clock_ref) {
            strict_aligned = true;
            strict_correcting = true;
            int32_t limit = interval / 2;
            int32_t late = (int32_t)(getTickDueMicros() - ext_clock_us) - (int32_t)interval;
            if (late > limit)
                late = limit;
            else if (late < -limit)
                late = -limit;
            interval -= late;
        }
    }

    if (interval > 0 && interval != strict_timer_us) {
        strict_timer_us = interval;
        setTimer(interval);
    }
    return due;
}

// is the timer tick covered by a pulse already received?
bool uClockClass::strictTickDue()
{
    if (external_ticks_remaining > 0) {
        // this close to the pulse it is the tick already played by the pulse itself,
        // unless there are ticks late from the previous pulse. Only one per pulse
        int32_t from_pulse = getTickDueMicros() - ext_clock_us;
        uint32_t interval = strict_interval_us;
        if (!strict_skipped && external_ticks_remaining < mod_clock_ref &&
            from_pulse > -(int32_t)interval && from_pulse < (int32_t)(interval / 2)) {
            strict_skipped = true;
            return false;
        }
        return true;
    }

    if (
        !external_clock_stalled
        && ext_clock_us > 0
        && clock_diff(ext_clock_us, micros()) > getExternalClockStallTimeout()
    ) {
        external_clock_stalled = true;
        #ifdef UCLOCK_ENABLE_TRACE
            traceEvent(TRACE_EXTERNAL_STALLED, UINT8_MAX, 0, 0, 0, -1,
                clock_diff(ext_clock_us, micros()));
        #endif
    }
    return false;
}

void uClockClass::strictPulse()
{
    // one long interval is a clock that stopped and is back, it says nothing about the
    // tempo. Two of them in a row are a slower tempo
    bool discontinuity = last_accepted_external_interval > 0 && !external_gap &&
        ext_interval > getExternalClockStallTimeout();
    external_gap = discontinuity;
    if (discontinuity) {
        for (uint8_t i = 0; i < ext_interval_buffer_size; i++)
            ext_interval_buffer[i] = 0;
        ext_interval_idx = 0;
        if (!external_clock_stalled) {
            external_clock_stalled = true;
            #ifdef UCLOCK_ENABLE_TRACE
                traceEvent(TRACE_EXTERNAL_STALLED, UINT8_MAX, 0, 0, 0, -1,
                       ext_interval);
            #endif
        }
    }

    if (external_clock_stalled) {
        external_clock_stalled = false;
        #ifdef UCLOCK_ENABLE_TRACE
            traceEvent(TRACE_EXTERNAL_RESUMED, UINT8_MAX, 0, 0, 0, -1,
                   ext_interval);
        #endif
    }

    if (!discontinuity)
        updateExternalTempo(ext_interval);
    // no interval measured yet
    if (strict_interval_us == 0)
        strict_interval_us = bpmToMicroSeconds(tempo);

    if (clock_state != STARTED)
        clock_state = STARTED;

    uint16_t low_ppqn_target_ticks = mod_clock_ref;
    if (input_ppqn < PPQN_24 && mod_clock_ref > 0) {
        uint16_t phase = tick % mod_clock_ref;
        if (phase > 0) {
            low_ppqn_target_ticks = phase < mod_clock_ref / 2
                ? mod_clock_ref - phase
                : (mod_clock_ref * 2) - phase;
            #ifdef UCLOCK_ENABLE_TRACE
                traceEvent(TRACE_PHASE_LOCK, UINT8_MAX, 0, 0, 0, -1,
                       (int32_t)low_ppqn_target_ticks - mod_clock_ref);
            #endif
        }

        uint32_t minimum_interval = 60000000UL / input_ppqn / MAX_BPM;
        uint32_t maximum_interval = 60000000UL / input_ppqn / MIN_BPM;
        uint32_t input_interval = !discontinuity && ext_interval >= minimum_interval &&
            ext_interval <= maximum_interval
            ? ext_interval
            : bpmToMicroSeconds(tempo) * mod_clock_ref;
        strict_interval_us = input_interval / low_ppqn_target_ticks;
    }

    #ifdef UCLOCK_ENABLE_TRACE
        uint16_t pending_count = external_ticks_remaining;
    #endif
    // clockMe() already holds the lock here
    if (input_ppqn < PPQN_24) {
        external_ticks_remaining = low_ppqn_target_ticks;
    } else {
        uint32_t authorized_ticks = (uint32_t)external_ticks_remaining +
            mod_clock_ref;
        external_ticks_remaining = authorized_ticks > UINT16_MAX
            ? UINT16_MAX
            : (uint16_t)authorized_ticks;
    }
    #ifdef UCLOCK_ENABLE_TRACE
        if (pending_count > 0)
            traceEvent(TRACE_EXTERNAL_CATCH_UP, UINT8_MAX, 0, 0, 0, -1,
                    pending_count);
    #endif
    strict_on_pulse = true;
    tick_on_pulse = true;
}

void uClockClass::setStrictExternalMode(bool strict) 
{
    ATOMIC(
        strict_tick_hook = [](uClockClass &clock) { return clock.strictTick(); };
        strict_pulse_hook = [](uClockClass &clock) { clock.strictPulse(); };
        strict_external_mode = strict;
    )
}
bool uClockClass::isStrictExternalMode() 
{
    return strict_external_mode;
}

uint32_t uClockClass::getExternalClockStallTimeout()
{
    if (last_accepted_external_interval == 0)
        return 250000;

    uint32_t timeout = last_accepted_external_interval * 4;
    return timeout < 20000 ? 20000 : timeout;
}

void uClockClass::updateExternalTempo(uint32_t interval)
{
    uint32_t minimum_interval = 60000000UL / input_ppqn / MAX_BPM;
    uint32_t maximum_interval = 60000000UL / input_ppqn / MIN_BPM;
    if (interval < minimum_interval || interval > maximum_interval)
        return;

    last_accepted_external_interval = interval;
    if (ext_interval_buffer == nullptr) {
        setExternalTempo(interval);
        return;
    }

    ext_interval_buffer[ext_interval_idx] = interval;
    if (++ext_interval_idx >= ext_interval_buffer_size)
        ext_interval_idx = 0;

    uint8_t tempo_window_size = input_ppqn < ext_interval_buffer_size
        ? input_ppqn
        : ext_interval_buffer_size;
    uint64_t total = 0;
    uint8_t count = 0;
    uint32_t minimum = UINT32_MAX;
    uint32_t maximum = 0;
    for (uint8_t offset = 0; offset < tempo_window_size; offset++) {
        uint8_t index = (ext_interval_idx + ext_interval_buffer_size - 1 - offset) %
            ext_interval_buffer_size;
        uint32_t sample = ext_interval_buffer[index];
        if (sample > 0) {
            total += sample;
            if (sample < minimum)
                minimum = sample;
            if (sample > maximum)
                maximum = sample;
            ++count;
        }
    }
    if (count == 0)
        return;

    if (count >= 3) {
        total -= minimum;
        total -= maximum;
        count -= 2;
    }
    setExternalTempo(total / count);
}

void uClockClass::setExternalTempo(uint32_t interval)
{
    float external_tempo = constrainBpm(freqToBpm(interval));
    if (external_tempo != tempo) {
        #ifdef UCLOCK_ENABLE_TRACE
            traceEvent(TRACE_TEMPO_CHANGE, UINT8_MAX, 0, 0, 0, -1,
                    (int32_t)(external_tempo * 1000.0f));
        #endif
        tempo = external_tempo;
    }
    // the timer takes it at the next tick, see strictTick()
    if (mod_clock_ref > 0)
        strict_interval_us = interval / mod_clock_ref;
}

void uClockClass::start()
{
    ATOMIC(resetCounters())
    start_timer = millis();
    #if defined(USE_UCLOCK_SOFTWARE_TIMER)
        softwareTimerRestart(micros());
    #endif

    if (clock_mode == INTERNAL_CLOCK) {
        ATOMIC(clock_state = STARTED)
    } else {
        ATOMIC(clock_state = STARTING)
    }

    #ifdef UCLOCK_ENABLE_TRACE
        traceEvent(TRACE_START);
    #endif

    if (onClockStartCallback)
        onClockStartCallback();
}

void uClockClass::stop()
{
    ATOMIC(clock_state = STOPPED)
    start_timer = 0;
    if (onClockStopCallback)
        onClockStopCallback();
}

void uClockClass::pause()
{
    if (clock_state == STARTED) {
        ATOMIC(clock_state = PAUSED)
        if (onClockPauseCallback)
            onClockPauseCallback();
    } else if (clock_state == PAUSED) {
        if (clock_mode == INTERNAL_CLOCK) {
            ATOMIC(clock_state = STARTED)
        } else if (clock_mode == EXTERNAL_CLOCK) {
            ATOMIC(clock_state = STARTING)
        }
        if (onClockContinueCallback)
            onClockContinueCallback();
    }
}

void uClockClass::setClockMode(ClockMode tempo_mode)
{
    ATOMIC(
        if (tempo_mode == EXTERNAL_CLOCK && clock_mode != EXTERNAL_CLOCK) {
            resetExternalClock();
            external_ticks_remaining = 0;
        }
        clock_mode = tempo_mode;
        if (clock_mode == EXTERNAL_CLOCK) {
            // trying to set external clock while playing?
            if (clock_state == STARTED)
                clock_state = STARTING;
        } else {
            // it was waiting for the external clock, nothing to wait for anymore
            if (clock_state == STARTING || clock_state == SYNCING)
                clock_state = STARTED;
            tick_on_pulse = false;
        }
    )
}

// forget the pulses received so far, their intervals and tempo reads
void uClockClass::resetExternalClock()
{
    ext_clock_us = 0;
    ext_clock_timestamp = 0;
    ext_clock_timestamp_valid = false;
    ext_interval = 0;
    last_accepted_external_interval = 0;
    external_clock_stalled = false;
    external_gap = false;
    phase_locked_tick = 0;
    ext_interval_idx = 0;
    for (uint8_t i = 0; ext_average_hook && i < ext_interval_buffer_size; i++)
        ext_interval_buffer[i] = 0;
}

uClockClass::ClockMode uClockClass::getClockMode()
{
    return clock_mode;
}

// for software timer implementation(fallback for no timer board support)
void uClockClass::run()
{
    #if defined(USE_UCLOCK_SOFTWARE_TIMER)
        // call software timer implementation
        softwareTimerHandler(micros());
    #endif
}

void uClockClass::run(uint32_t until_micros)
{
    #if defined(USE_UCLOCK_SOFTWARE_TIMER)
        softwareTimerHandler(until_micros);
    #else
        (void)until_micros;
    #endif
}

uint32_t uClockClass::getTickDueMicros()
{
    #if defined(USE_UCLOCK_SOFTWARE_TIMER)
        return softwareTimerTickDueMicros();
    #else
        return micros();
    #endif
}

void uClockClass::stepSeqHook(uClockClass &clock)
{
    clock.stepSeqTick();
}

// alloc once and forever policy
void uClockClass::initTracks(uint8_t track_number)
{
    TRACK_SLOT * new_tracks = new TRACK_SLOT[track_number];
    ATOMIC(
        // already playing? go on from the next step
        for (uint8_t track = 0; tick > 0 && track < track_number; track++) {
            new_tracks[track].mod_step_counter = tick % mod_step_ref;
            new_tracks[track].step_counter = (tick + mod_step_ref - 1) / mod_step_ref;
        }
        tracks = new_tracks;
        track_slots_size = track_number;
        step_seq_hook = stepSeqHook;
    )
}

// each step has its own place on the tick count, moved by its shuffle offset. A step that
// is late for any reason plays now, so the ones after it are never moved
bool uClockClass::isStepDue(uint8_t track, int8_t offset)
{
    return (int32_t)(tracks[track].step_counter * mod_step_ref + offset - tick) <= 0;
}

void uClockClass::stepSeqTick()
{
    for (uint8_t track=0; track < track_slots_size; track++) {
        bool stepProcess = false;
        if (tracks[track].mod_step_counter >= mod_step_ref)
            tracks[track].mod_step_counter = 0;
        if (!shuffle_hook || !tracks[track].shuffle.tmplt.active)
            stepProcess = isStepDue(track, 0);
        else
            stepProcess = shuffle_hook(*this, track);

        if (stepProcess) {
            #ifdef UCLOCK_ENABLE_TRACE
                int8_t shuffle_value = 0;
                int16_t shuffle_target = 0;
                if (tracks[track].shuffle.tmplt.active) {
                    shuffle_value = tracks[track].shuffle.current_shff;
                    shuffle_target = shuffle_value >= 0
                        ? shuffle_value
                        : mod_step_ref + shuffle_value;
                }
                traceEvent(TRACE_STEP_FIRE, track, tracks[track].step_counter,
                        tracks[track].mod_step_counter, shuffle_value, shuffle_target);
            #endif
            if (onStepGlobalCallback)
                onStepGlobalCallback(tracks[track].step_counter);
            if (onStepMultiCallback)
                onStepMultiCallback(tracks[track].step_counter, track);

            // going forward to the next step call
            ++tracks[track].step_counter;
            tracks[track].shuffle.current_shff_valid = false;
        }
        ++tracks[track].mod_step_counter;
    }

    #ifdef UCLOCK_ENABLE_TRACE
        if (track_slots_size > 1) {
            for (uint8_t track = 1; track < track_slots_size; track++) {
                if (tracks[track].mod_step_counter != tracks[0].mod_step_counter) {
                    traceEvent(TRACE_STEP_PHASE_DIVERGED, track, tracks[track].step_counter,
                            tracks[track].mod_step_counter, 0, tracks[0].mod_step_counter,
                            (int32_t)tracks[track].mod_step_counter - tracks[0].mod_step_counter);
                }
            }
        }
    #endif
}

void uClockClass::setShuffle(bool active, uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size)
        return;

    ATOMIC(
        if (tracks[track].shuffle.tmplt.active != active) {
            #ifdef UCLOCK_ENABLE_TRACE
                bool previous = tracks[track].shuffle.tmplt.active;
            #endif
            shuffle_hook = [](uClockClass &clock, uint8_t track) { return clock.processShuffle(track); };
            tracks[track].shuffle.tmplt.active = active;
            tracks[track].shuffle.current_shff_valid = false;
            tracks[track].shuffle.shuffle_length_ctrl = 0;
            #ifdef UCLOCK_ENABLE_TRACE
                traceEvent(TRACE_SHUFFLE_STATE, track, tracks[track].step_counter,
                       tracks[track].mod_step_counter, active ? 1 : 0, -1,
                       previous ? 1 : 0);
            #endif
        }
    )
}

bool uClockClass::isShuffled(uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size)
        return false;

    return tracks[track].shuffle.tmplt.active;
}

void uClockClass::setShuffleSize(uint8_t size, uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size || size == 0)
        return;

    if (size > MAX_SHUFFLE_TEMPLATE_SIZE)
        size = MAX_SHUFFLE_TEMPLATE_SIZE;
    ATOMIC(tracks[track].shuffle.tmplt.size = size)
}

void uClockClass::setShuffleData(uint8_t step, int8_t tick, uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size)
        return;

    if (step >= MAX_SHUFFLE_TEMPLATE_SIZE)
        return;

    ATOMIC(
        #ifdef UCLOCK_ENABLE_TRACE
            int8_t previous = tracks[track].shuffle.tmplt.step[step];
        #endif
        tracks[track].shuffle.tmplt.step[step] = tick;
        #ifdef UCLOCK_ENABLE_TRACE
            if (previous != tick)
                traceEvent(TRACE_SHUFFLE_CHANGE, track, step,
                    tracks[track].mod_step_counter, tick, -1, previous);
        #endif
    )
}

void uClockClass::setShuffleTemplate(const int8_t * shuff, uint8_t size, uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size || shuff == nullptr || size == 0)
        return;

    if (size > MAX_SHUFFLE_TEMPLATE_SIZE)
        size = MAX_SHUFFLE_TEMPLATE_SIZE;

    ATOMIC(
        tracks[track].shuffle.tmplt.size = size;
        for (uint8_t i = 0; i < size; i++) {
            #ifdef UCLOCK_ENABLE_TRACE
                int8_t previous = tracks[track].shuffle.tmplt.step[i];
            #endif
            tracks[track].shuffle.tmplt.step[i] = shuff[i];
            #ifdef UCLOCK_ENABLE_TRACE
                if (previous != shuff[i])
                    traceEvent(TRACE_SHUFFLE_CHANGE, track, i,
                            tracks[track].mod_step_counter, shuff[i], -1, previous);
            #endif
        }
    )
}

int16_t uClockClass::getShuffleLength(uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size)
        return 0;

    int16_t length = 0;
    ATOMIC(length = tracks[track].shuffle.shuffle_length_ctrl)
    return length;
}

int8_t uClockClass::getShuffleOffset(uint32_t step, uint8_t track)
{
    if (tracks == nullptr || track >= track_slots_size || tracks[track].shuffle.tmplt.size == 0)
        return 0;

    // less than one step for each side, at the resolution in use now
    int16_t limit = output_ppqn / 4 - 1;
    int8_t offset = tracks[track].shuffle.tmplt.step[step % tracks[track].shuffle.tmplt.size];
    if (offset > limit)
        return limit;
    if (offset < -limit)
        return -limit;
    return offset;
}

bool uClockClass::processShuffle(uint8_t track)
{
    if (tracks == nullptr)
        return false;

    if (tracks[track].shuffle.tmplt.size == 0) {
        #ifdef UCLOCK_ENABLE_TRACE
            traceEvent(TRACE_INVALID_STATE, track, tracks[track].step_counter,
                   tracks[track].mod_step_counter, 0, -1, 1);
        #endif
        return false;
    }

    SHUFFLE_DATA &shuffle = tracks[track].shuffle;

    // the offset is kept until its step plays, template edits are for the steps after it
    if (!shuffle.current_shff_valid) {
        shuffle.current_shff = getShuffleOffset(tracks[track].step_counter, track);
        shuffle.current_shff_valid = true;
    }

    if (!isStepDue(track, shuffle.current_shff))
        return false;

    // difference to the next step, for the length of the current note
    shuffle.shuffle_length_ctrl = getShuffleOffset(tracks[track].step_counter + 1, track) -
        shuffle.current_shff;
    return true;
}

uint32_t uClockClass::bpmToMicroSeconds(float bpm)
{
    return (60000000.0f / (float)output_ppqn / bpm);
}

void uClockClass::calculateReferencedata()
{
    mod_clock_ref = output_ppqn / input_ppqn;
    mod_step_ref = output_ppqn / 4;
    // sync callback references update
    for (uint8_t i = 0; sync_hook && i < sync_callback_size; i++)
        sync_callbacks[i].sync_ref = output_ppqn / sync_callbacks[i].resolution;
}

// position of a tick at another resolution, rounded up: the next tick to play is never one
// that was already played. Quarters and remainder apart, so it fits 32 bits
static uint32_t convert_tick(uint32_t tick, uint16_t from_ppqn, uint16_t to_ppqn)
{
    return tick / from_ppqn * to_ppqn +
        (tick % from_ppqn * to_ppqn + from_ppqn - 1) / from_ppqn;
}

void uClockClass::setOutputPPQN(PPQNResolution resolution)
{
    // dont allow PPQN lower than PPQN_4 for output clock (to avoid problems with mod_step_ref)
    if (resolution < PPQN_4)
        return;

    // the input clock has to divide it, see setInputPPQN()
    if (resolution % input_ppqn != 0)
        return;

    // all the sync outputs already set have to be played from it
    for (uint8_t i = 0; sync_hook && i < sync_callback_size; i++) {
        if (resolution % sync_callbacks[i].resolution != 0)
            return;
    }

    float bpm = 0;
    ATOMIC(
        uint32_t position = convert_tick(tick, output_ppqn, resolution);
        // the ticks still allowed by the last pulse end at the same place
        if (strict_tick_hook)
            external_ticks_remaining = convert_tick(tick + external_ticks_remaining,
                output_ppqn, resolution) - position;
        output_ppqn = resolution;
        calculateReferencedata();
        if (position > 0)
            alignClock(position);
        bpm = tempo;
        if (strict_tick_hook) {
            strict_timer_us = 0;
            if (strict_interval_us > 0)
                strict_interval_us = bpmToMicroSeconds(bpm);
        }
    )
    // same tempo, but the ticks have another size now
    uClockSetTimerTempo(bpm);
}

void uClockClass::setInputPPQN(PPQNResolution resolution)
{
    // dont allow input_ppqn greater than output_ppqn, or one that doesn't divide it
    if (output_ppqn % resolution != 0)
        return;

    ATOMIC(
        bool changed = resolution != input_ppqn;
        input_ppqn = resolution;
        calculateReferencedata();
        if (changed) {
            // intervals and pulses received until now were at the old resolution
            resetExternalClock();
            if (tick > 0) {
                mod_clock_counter = tick % mod_clock_ref;
                int_clock_tick = (tick + mod_clock_ref - 1) / mod_clock_ref;
                ext_clock_tick = int_clock_tick;
            }
        }
    )
}

void uClockClass::setOnSync(PPQNResolution resolution, void (*callback)(uint32_t tick)) {
    // it has to divide the output resolution to be played right
    if (callback == nullptr || output_ppqn % resolution != 0)
        return;

    SyncCallback * new_sync_callbacks = new SyncCallback[sync_callback_size + 1];
    uint16_t sync_ref = output_ppqn / resolution;
    new_sync_callbacks[sync_callback_size].callback = callback;
    new_sync_callbacks[sync_callback_size].resolution = resolution;
    new_sync_callbacks[sync_callback_size].sync_ref = sync_ref;

    // copy and swap under the lock: the timer may already be running, and a tick in between
    // would be lost for the outputs already set
    SyncCallback * old_sync_callbacks = sync_callbacks;
    ATOMIC(
        for (uint8_t i = 0; i < sync_callback_size; i++)
            new_sync_callbacks[i] = sync_callbacks[i];
        new_sync_callbacks[sync_callback_size].mod_counter = tick % sync_ref;
        new_sync_callbacks[sync_callback_size].tick = (tick + sync_ref - 1) / sync_ref;
        sync_callbacks = new_sync_callbacks;
        ++sync_callback_size;
        sync_hook = [](uClockClass &clock) { clock.onSyncTick(); };
    )
    delete[] old_sync_callbacks;
}

void uClockClass::onSyncTick()
{
    for (uint8_t i = 0; i < sync_callback_size; i++) {
        if (sync_callbacks[i].mod_counter >= sync_callbacks[i].sync_ref)
            sync_callbacks[i].mod_counter = 0;
        if (sync_callbacks[i].mod_counter == 0) {
            if (sync_callbacks[i].callback)
                sync_callbacks[i].callback(sync_callbacks[i].tick);
            // tick sync callback
            ++sync_callbacks[i].tick;
        }
        ++sync_callbacks[i].mod_counter;
    }
}

void uClockClass::setTempo(float bpm)
{
    if (clock_mode == EXTERNAL_CLOCK)
        return;

    if (bpm < MIN_BPM || bpm > MAX_BPM)
        return;

    ATOMIC(tempo = bpm)

    if (strict_tick_hook)
        strict_timer_us = 0;
    uClockSetTimerTempo(bpm);
}

float uClockClass::getTempo()
{
    if (clock_mode == EXTERNAL_CLOCK) {
        uint32_t interval = 0;
        if (ext_average_hook && ext_interval_buffer != nullptr) {
            interval = ext_average_hook(*this);
        } else {
            ATOMIC(interval = last_accepted_external_interval)
        }
        if (interval > 0)
            return constrainBpm(freqToBpm(interval));
    }
    return tempo;
}

uint32_t uClockClass::averageExternalInterval()
{
    uint64_t acc = 0;
    uint8_t valid_buffer_size = 0;
    for (uint8_t i=0; i < ext_interval_buffer_size; i++) {
        if (ext_interval_buffer[i] > 0) {
            ATOMIC(acc += ext_interval_buffer[i])
            ++valid_buffer_size;
        }
    }
    return valid_buffer_size > 0 ? acc / valid_buffer_size : 0;
}

bool uClockClass::syncInternalClockToBeat(uint32_t observed_at_us)
{
    uint32_t last_tick_us = 0;
    uint32_t last_tick = 0;
    ATOMIC(
        phase_slew_hook = [](uClockClass &clock) { clock.phaseSlewTick(); };
        last_tick_us = last_internal_tick_us;
        last_tick = tick > 0 ? tick - 1 : 0;
    )

    if (clock_mode != INTERNAL_CLOCK || clock_state != STARTED ||
        last_tick_us == 0 || output_ppqn == 0)
        return false;

    uint32_t tick_interval = bpmToMicroSeconds(tempo);
    int32_t beat_interval = tick_interval * output_ppqn;
    // the beat can be older than the last tick
    int32_t elapsed = (int32_t)(observed_at_us - last_tick_us) % beat_interval;
    int32_t correction = (int32_t)((last_tick % output_ppqn) * tick_interval) + elapsed;
    // to the nearest beat
    while (correction > beat_interval / 2)
        correction -= beat_interval;
    while (correction < -(beat_interval / 2))
        correction += beat_interval;

    ATOMIC(
        internal_phase_correction_us = correction;
        internal_phase_correction_remaining_us = correction;
        internal_phase_slew_ticks_remaining = output_ppqn;
    )
    return true;
}

// spread the correction over the next ticks
void uClockClass::phaseSlewTick()
{
    if (internal_phase_slew_ticks_remaining == 0 && !internal_phase_timer_adjusted)
        return;

    uint32_t base_interval = bpmToMicroSeconds(tempo);
    if (internal_phase_slew_ticks_remaining == 0) {
        setTimer(base_interval);
        internal_phase_timer_adjusted = false;
        return;
    }

    int32_t adjustment = internal_phase_correction_remaining_us /
        (int32_t)internal_phase_slew_ticks_remaining;
    if (adjustment == 0 && internal_phase_correction_remaining_us != 0)
        adjustment = internal_phase_correction_remaining_us > 0 ? 1 : -1;

    int32_t adjusted_interval = (int32_t)base_interval + adjustment;
    int32_t minimum_interval = (int32_t)base_interval / 2;
    int32_t maximum_interval = (int32_t)base_interval +
        (int32_t)base_interval / 2;
    if (adjusted_interval < minimum_interval)
        adjusted_interval = minimum_interval;
    else if (adjusted_interval > maximum_interval)
        adjusted_interval = maximum_interval;

    adjustment = adjusted_interval - (int32_t)base_interval;
    internal_phase_correction_remaining_us -= adjustment;
    --internal_phase_slew_ticks_remaining;
    setTimer((uint32_t)adjusted_interval);
    internal_phase_timer_adjusted = true;
}

int32_t uClockClass::getInternalPhaseCorrectionUs()
{
    int32_t correction = 0;
    ATOMIC(correction = internal_phase_correction_us)
    return correction;
}

uint16_t uClockClass::getInternalPhaseSlewTicksRemaining()
{
    uint16_t remaining = 0;
    ATOMIC(remaining = internal_phase_slew_ticks_remaining)
    return remaining;
}

float inline uClockClass::freqToBpm(uint32_t freq)
{
    float usecs = 1/((float)freq/1000000.0);
    return (float)((float)(usecs/(float)input_ppqn) * 60.0);
}

float inline uClockClass::constrainBpm(float bpm)
{
    return (bpm < MIN_BPM) ? MIN_BPM : ( bpm > MAX_BPM ? MAX_BPM : bpm );
}

void uClockClass::setExtIntervalBuffer(size_t buffer_size)
{
    if (ext_interval_buffer != nullptr || buffer_size == 0)
        return;
    if (buffer_size > 254)
        buffer_size = 254;

    // alloc once and forever policy
    uint32_t * buffer = new uint32_t[buffer_size];
    for (uint8_t i=0; i < buffer_size; i++)
        buffer[i] = 0;

    ATOMIC(
        ext_interval_buffer = buffer;
        ext_interval_buffer_size = buffer_size;
        ext_average_hook = [](uClockClass &clock) { return clock.averageExternalInterval(); };
    )
}

void uClockClass::setPhaseLockQuartersCount(uint8_t count)
{
    if (count == 0)
        count = 1;
    ATOMIC(phase_lock_quarters = count)
}

static uint32_t move_back(uint32_t counter, uint32_t periods)
{
    return counter > periods ? counter - periods : 0;
}

// move the counters back by the current position instead of clearing them: the ones already
// played on this tick are one ahead of the others, and have to stay one ahead
void uClockClass::resetPosition()
{
    ATOMIC(
        if (tick > 0) {
            // all by the same amount, to keep the lead or lag of the internal tick (phase lock)
            uint32_t pulses = (tick + mod_clock_ref - 1) / mod_clock_ref;
            int_clock_tick -= pulses;
            ext_clock_tick -= pulses;
            phase_locked_tick -= pulses;
            for (uint8_t i = 0; sync_hook && i < sync_callback_size; i++)
                sync_callbacks[i].tick = move_back(sync_callbacks[i].tick,
                    (tick + sync_callbacks[i].sync_ref - 1) / sync_callbacks[i].sync_ref);
            uint32_t steps = (tick + mod_step_ref - 1) / mod_step_ref;
            for (uint8_t track = 0; step_seq_hook && track < track_slots_size; track++) {
                tracks[track].step_counter = move_back(tracks[track].step_counter, steps);
                // it can be the offset of another step now
                tracks[track].shuffle.current_shff_valid = false;
            }
            tick = 0;
        }
    )
}

bool uClockClass::resetCountersToPosition(uint32_t output_tick)
{
    bool valid = true;
    ATOMIC(
        valid = mod_clock_ref != 0 && mod_step_ref != 0;
        for (uint8_t index = 0; index < sync_callback_size; ++index) {
            valid = valid && sync_callbacks[index].sync_ref != 0;
        }
        if (valid) {
            resetCounters();
            alignCounters(output_tick);
            ext_clock_tick = int_clock_tick;
        }
    )
    return valid;
}

void uClockClass::resetCounters()
{
    tick = 0;
    mod_clock_counter = 0;
    int_clock_tick = 0;
    ext_clock_tick = 0;
    resetExternalClock();
    external_ticks_remaining = 0;
    tick_on_pulse = false;
    last_internal_tick_us = 0;
    if (strict_tick_hook) {
        strict_interval_us = 0;
        strict_on_pulse = false;
        strict_skipped = false;
        strict_aligned = false;
        strict_correcting = false;
    }
    if (phase_slew_hook) {
        internal_phase_correction_us = 0;
        internal_phase_correction_remaining_us = 0;
        internal_phase_slew_ticks_remaining = 0;
        internal_phase_timer_adjusted = false;
    }

    // sync output counters
    for (uint8_t i = 0; sync_hook && i < sync_callback_size; i++) {
        sync_callbacks[i].mod_counter = 0;
        sync_callbacks[i].tick = 0;
    }

    // stepseq counters
    for (uint8_t track=0; step_seq_hook && track < track_slots_size; track++) {
        tracks[track].step_counter = 0;
        tracks[track].mod_step_counter = 0;
        tracks[track].shuffle.current_shff_valid = false;
    }
}

#ifdef UCLOCK_ENABLE_TRACE
    void uClockClass::traceEvent(TraceEventType type, uint8_t track, uint32_t step,
                                uint16_t step_phase, int8_t shuffle_value,
                                int16_t shuffle_target, int32_t value)
    {
        // a buffer the board could not allocate, or a frozen trace, only counts drops
        if (trace_events == nullptr || trace_frozen) {
            ++trace_dropped;
            return;
        }

        uint16_t head = trace_head;
        TraceEvent &event = trace_events[head];
        event.timestamp_us = micros();
        event.tick = tick;
        event.int_clock_tick = int_clock_tick;
        event.ext_clock_tick = ext_clock_tick;
        event.step = step;
        event.value = value;
        event.mod_clock_counter = mod_clock_counter;
        event.mod_step_counter = step_phase;
        event.shuffle_target = shuffle_target;
        event.shuffle_value = shuffle_value;
        event.track = track;
        event.type = type;
        event.clock_state = clock_state;
        event.handler_depth = int_overflow_counter > ext_overflow_counter
            ? int_overflow_counter
            : ext_overflow_counter;

        uint16_t next = (head + 1) % UCLOCK_TRACE_BUFFER_SIZE;
        if (next == trace_tail) {
            trace_tail = (trace_tail + 1) % UCLOCK_TRACE_BUFFER_SIZE;
            ++trace_dropped;
        }
        trace_head = next;

        if (type == TRACE_STEP_PHASE_DIVERGED || type == TRACE_EXTERNAL_REENTRY ||
            type == TRACE_INVALID_STATE)
            trace_frozen = true;
    }

    bool uClockClass::popTraceEvent(TraceEvent &event)
    {
        bool available = false;
        ATOMIC(
            if (trace_tail != trace_head) {
                event = trace_events[trace_tail];
                trace_tail = (trace_tail + 1) % UCLOCK_TRACE_BUFFER_SIZE;
                available = true;
            }
        )
        return available;
    }

    void uClockClass::clearTrace()
    {
        ATOMIC(
            trace_head = 0;
            trace_tail = 0;
            trace_dropped = 0;
            trace_frozen = false;
        )
    }

    uint32_t uClockClass::getTraceDroppedCount()
    {
        uint32_t dropped = 0;
        ATOMIC(dropped = trace_dropped)
        return dropped;
    }

    bool uClockClass::isTraceFrozen()
    {
        bool frozen = false;
        ATOMIC(frozen = trace_frozen)
        return frozen;
    }
#endif

void uClockClass::tap()
{
    // we can make use of mod_sync1_ref for tap
    //uint8_t mod_tap_ref = output_ppqn / PPQN_1;
    // we only set tap if ClockMode is INTERNAL_CLOCK

    // @@TODO: this can probably be replaced by syncInternalClockToBeat now?
}

// elapsed time support
uint8_t uClockClass::getNumberOfSeconds(uint32_t time)
{
    if ( time == 0 ) {
        return time;
    }
    return ((_millis - time) / 1000) % SECS_PER_MIN;
}

uint8_t uClockClass::getNumberOfMinutes(uint32_t time)
{
    if ( time == 0 ) {
        return time;
    }
    return (((_millis - time) / 1000) / SECS_PER_MIN) % SECS_PER_MIN;
}

uint8_t uClockClass::getNumberOfHours(uint32_t time)
{
    if ( time == 0 ) {
        return time;
    }
    return (((_millis - time) / 1000) % SECS_PER_DAY) / SECS_PER_HOUR;
}

uint8_t uClockClass::getNumberOfDays(uint32_t time)
{
    if ( time == 0 ) {
        return time;
    }
    return ((_millis - time) / 1000) / SECS_PER_DAY;
}

uint32_t uClockClass::getNowTimer()
{
    return _millis;
}

uint32_t uClockClass::getPlayTime()
{
    return start_timer;
}

uint16_t uClockClass::getIntOverflowCounter()
{
    uint16_t counter = 0;
    ATOMIC(counter = int_overflow_counter)
    return counter;
}

uint16_t uClockClass::getExtOverflowCounter()
{
    uint16_t counter = 0;
    ATOMIC(counter = ext_overflow_counter)
    return counter;
}

bool uClockClass::isExternalClockStalled()
{
    return external_clock_stalled;
}

uint16_t uClockClass::getExternalTicksRemaining()
{
    uint16_t remaining = 0;
    ATOMIC(remaining = external_ticks_remaining)
    return remaining;
}

uint32_t uClockClass::getLastAcceptedExternalInterval()
{
    uint32_t interval = 0;
    ATOMIC(interval = last_accepted_external_interval)
    return interval;
}

uint32_t uClockClass::getExternalClockPulseAge()
{
    uint32_t last_pulse_us = 0;
    ATOMIC(last_pulse_us = ext_clock_us)
    return last_pulse_us == 0 ? 0 : clock_diff(last_pulse_us, micros());
}

} } // end namespace umodular::clock

umodular::clock::uClockClass uClock;
