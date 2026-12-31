/*!
 *  @file       uClock.h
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

#ifndef __U_CLOCK_H__
#define __U_CLOCK_H__

#include <Arduino.h>
#include <inttypes.h>

#define UCLOCK_HAS_STRICT_EXTERNAL_MODE
#define UCLOCK_HAS_RESET_POSITION

namespace umodular { namespace clock {

// Shuffle templates are specific for each PPQN output resolution
// min: -(output_ppqn/4)+1 ticks
// max: (output_ppqn/4)-1 ticks
// values out of this range are played as the closest limit
// adjust the size of you template if more than 16 shuffle step info needed
#define MAX_SHUFFLE_TEMPLATE_SIZE   16

#define MIN_BPM	1
#define MAX_BPM	500

#define PHASE_FACTOR 16

#define MICROS_PER_MIN (60000000UL)
#define SECS_PER_MIN  (60UL)
#define SECS_PER_HOUR (3600UL)
#define SECS_PER_DAY  (SECS_PER_HOUR * 24L)

#ifndef MINIMUM_SYNC_COUNTER
    #define MINIMUM_SYNC_COUNTER 4
#endif

#ifdef UCLOCK_ENABLE_TRACE
    #ifndef UCLOCK_TRACE_BUFFER_SIZE
        // 36 bytes per event. A board that can't allocate the buffer gets
        // tracing disabled, see traceEvent()
        #define UCLOCK_TRACE_BUFFER_SIZE 1024
    #endif
#endif

class uClockClass {

    public:
        enum ClockMode {
            INTERNAL_CLOCK = 0,
            EXTERNAL_CLOCK
        };

        enum ClockState {
            STOPPED = 0,
            STOPED = STOPPED, // old spelling, kept for existing sketches
            PAUSED,
            STARTING,
            SYNCING,
            STARTED
        };

        enum PPQNResolution {
            PPQN_1 = 1,
            PPQN_2 = 2,
            PPQN_4 = 4,
            PPQN_8 = 8,
            PPQN_12 = 12,
            PPQN_16 = 16,
            PPQN_24 = 24,
            PPQN_48 = 48,
            PPQN_96 = 96,
            PPQN_384 = 384,
            PPQN_480 = 480,
            PPQN_960 = 960
        };

        ClockState clock_state = STOPPED;

        uClockClass();
        ~uClockClass();

        // set main input and output clock rates
        void setOutputPPQN(PPQNResolution resolution);
        void setInputPPQN(PPQNResolution resolution);
        PPQNResolution getOutputPPQN() const {
            return output_ppqn;
        }
        
        // callbacks setup
        void setOnOutputPPQN(void (*callback)(uint32_t tick)) {
            onOutputPPQNCallback = callback;
        }

        void setOnOutputPPQNEnd(void (*callback)(uint32_t tick)) {
            onOutputPPQNEndCallback = callback;
        }

        // multiple output sync clock signatures callback register
        // on ESP32 call it before start(): the clock runs on its own task there,
        // and could read the sync outputs while they are changing
        void setOnSync(PPQNResolution resolution, void (*callback)(uint32_t tick));

        void setOnClockStart(void (*callback)()) {
            onClockStartCallback = callback;
        }

        void setOnClockStop(void (*callback)()) {
            onClockStopCallback = callback;
        }

        void setOnClockPause(void (*callback)()) {
            onClockPauseCallback = callback;
        }

        void setOnClockContinue(void (*callback)()) {
            onClockContinueCallback = callback;
        }

        // Step Seq extension support?
        // Step Seq supports per track control:
        // shuffle: YES
        // shift: ROADMAP
        // direction: ROADMAP
        // keep API compatibility for setOnStep global track
        // a re-registration only swaps the callback: the tracks are allocated once and forever
        void setOnStep(void (*callback)(uint32_t step)) {
            onStepGlobalCallback = callback;
            if (tracks == nullptr)
                initTracks(1);
        }
        // extended stepSeq multitrack support for setOnStep
        void setOnStep(void (*callback)(uint32_t step, uint8_t track), uint8_t track_number) {
            onStepMultiCallback = callback;
            if (tracks == nullptr)
                initTracks(track_number);
        }

        void init();

        // the main processing of internal and external tick system
        void handleInternalClock();
        void handleExternalClock();

        // external class control
        void start();
        void stop();
        void pause();
        void setTempo(float bpm);
        float getTempo();
        bool syncInternalClockToBeat(uint32_t observed_at_us);
        int32_t getInternalPhaseCorrectionUs();
        uint16_t getInternalPhaseSlewTicksRemaining();

        // Step Seq extension for global and multi track sequences control
        // void setShift(int8_t shift, uint8_t track = 0);
        // void setDirection(uint8_t direction, uint8_t track = 0);
        void setShuffle(bool active, uint8_t track = 0);
        bool isShuffled(uint8_t track = 0);
        void setShuffleSize(uint8_t size, uint8_t track = 0);
        void setShuffleData(uint8_t step, int8_t tick, uint8_t track = 0);
        void setShuffleTemplate(const int8_t * shuff, uint8_t size, uint8_t track = 0);
        int8_t getShuffleOffset(uint32_t step, uint8_t track = 0);
        // Difference between the next and current shuffle offsets, in output-PPQN ticks.
        // 0 if shuffle is off. It fits an int8_t up to PPQN_96
        int16_t getShuffleLength(uint8_t track = 0);

        // for software timer implementation(fallback for no board support)
        void run();
        // Software timer: fire the ticks due up to this time. Pass micros() plus a lookahead to
        // work ticks out early, and use getTickDueMicros() to schedule their output.
        void run(uint32_t until_micros);
        // When the tick being handled was due, in micros(). With the software timer it can be a
        // little before micros() (the loop was late) or after it (run() with a lookahead).
        // Hardware timers fire on time, so there it is just micros().
        uint32_t getTickDueMicros();

        // external timing control
        void setClockMode(ClockMode tempo_mode);
        ClockMode getClockMode();
        void clockMe();
        void clockMeAt(uint32_t observed_at_us);

        // strict external clock mode functions
        void setStrictExternalMode(bool strict);
        bool isStrictExternalMode();
        void setPhaseLockQuartersCount(uint8_t count);
        // for smooth slave tempo calculate display you should raise the
        // buffer_size of ext_interval_buffer in between 64 to 128. 254 max size.
        // note: this doesn't impact on sync time, only display time getTempo()
        // if you dont call it, getTempo() reads the last interval and no memory is used
        void setExtIntervalBuffer(size_t buffer_size);

        // todo!
        void tap();

        // elapsed time support
        uint8_t getNumberOfSeconds(uint32_t time);
        uint8_t getNumberOfMinutes(uint32_t time);
        uint8_t getNumberOfHours(uint32_t time);
        uint8_t getNumberOfDays(uint32_t time);
        uint32_t getNowTimer();
        uint32_t getPlayTime();

        // interrupt overflow debug
        uint16_t getIntOverflowCounter();
        uint16_t getExtOverflowCounter();
        bool isExternalClockStalled();
        uint16_t getExternalTicksRemaining();
        uint32_t getLastAcceptedExternalInterval();
        uint32_t getExternalClockPulseAge();

#ifdef UCLOCK_ENABLE_TRACE
        enum TraceEventType : uint8_t {
            TRACE_START,
            TRACE_EXTERNAL_PULSE,
            TRACE_EXTERNAL_TIMING_DELTA,
            TRACE_PHASE_ERROR,
            TRACE_PHASE_LOCK,
            TRACE_TEMPO_CHANGE,
            TRACE_STEP_FIRE,
            TRACE_STEP_PHASE_DIVERGED,
            TRACE_SHUFFLE_CHANGE,
            TRACE_SHUFFLE_STATE,
            TRACE_INTERNAL_REENTRY,
            TRACE_EXTERNAL_REENTRY,
            TRACE_EXTERNAL_STALLED,
            TRACE_EXTERNAL_RESUMED,
            TRACE_EXTERNAL_CATCH_UP,
            TRACE_INVALID_STATE
        };

        struct TraceEvent {
            uint32_t timestamp_us;
            uint32_t tick;
            uint32_t int_clock_tick;
            uint32_t ext_clock_tick;
            uint32_t step;
            int32_t value;
            uint16_t mod_clock_counter;
            uint16_t mod_step_counter;
            int16_t shuffle_target;
            int8_t shuffle_value;
            uint8_t track;
            uint8_t type;
            uint8_t clock_state;
            uint8_t handler_depth;
        };

        bool popTraceEvent(TraceEvent &event);
        void clearTrace();
        uint32_t getTraceDroppedCount();
        bool isTraceFrozen();
#endif

        uint32_t bpmToMicroSeconds(float bpm);
        
        void resetCounters();
        bool resetCountersToPosition(uint32_t output_tick);
        // Back to tick 0 while running, without disturbing the clock: unlike resetCounters(), the
        // ticks still owed for the current external pulse, the last pulse's time and the tempo
        // history are kept, and so is where each counter is within its period. Called from any
        // tick callback (eg to restart at a bar), that tick becomes tick 0, and what was already
        // played on it is not played again. Call it on a beat: the sync outputs keep their places.
        void resetPosition();

#if !defined(UCLOCK_UNIT_TEST)
    private:
#endif
        float inline freqToBpm(uint32_t freq);
        float inline constrainBpm(float bpm);
        void calculateReferencedata();

        // Optional features, you only pay for what you use: the clock core reaches
        // them only by these hooks, and only their own setters install the hooks.
        // A sketch that never calls the setter gets the feature removed at link time.
        // Never call an optional feature directly from the clock core.
        static void (*step_seq_hook)(uClockClass &clock);               // setOnStep()
        static bool (*shuffle_hook)(uClockClass &clock, uint8_t track); // setShuffle()
        static void (*sync_hook)(uClockClass &clock);                   // setOnSync()
        static bool (*strict_tick_hook)(uClockClass &clock);            // setStrictExternalMode()
        static void (*strict_pulse_hook)(uClockClass &clock);           // setStrictExternalMode()
        static void (*phase_slew_hook)(uClockClass &clock);             // syncInternalClockToBeat()
        static uint32_t (*ext_average_hook)(uClockClass &clock);        // setExtIntervalBuffer()
        static void stepSeqHook(uClockClass &clock);

        // callbacks
        void (*onOutputPPQNCallback)(uint32_t tick) = nullptr;
        void (*onOutputPPQNEndCallback)(uint32_t tick) = nullptr;
        void (*onClockStartCallback)() = nullptr;
        void (*onClockStopCallback)() = nullptr;
        void (*onClockPauseCallback)() = nullptr;
        void (*onClockContinueCallback)() = nullptr;
        // step seq extension for global and multi track sequences control
        void (*onStepGlobalCallback)(uint32_t step) = nullptr;
        void (*onStepMultiCallback)(uint32_t step, uint8_t track) = nullptr;
        

        typedef struct {
            bool active = false;
            uint8_t size = MAX_SHUFFLE_TEMPLATE_SIZE;
            int8_t step[MAX_SHUFFLE_TEMPLATE_SIZE] = {0}; // int8 supports max PPQN_480 of internal clock resolution
        } SHUFFLE_TEMPLATE;
        
        typedef struct {
            volatile SHUFFLE_TEMPLATE tmplt;
            int8_t current_shff = 0;
            bool current_shff_valid = false;
            volatile int16_t shuffle_length_ctrl = 0;
        } SHUFFLE_DATA;
        
        typedef struct {
            SHUFFLE_DATA shuffle;
            //int8_t shift = 0;
            //uint8_t direction = 0;
            uint32_t step_counter = 0;
            uint8_t mod_step_counter = 0;
        } TRACK_SLOT;
        
        // sync callback structure for dynamic multiple sync outputs support
        struct SyncCallback {
            void (*callback)(uint32_t tick) = nullptr;
            uint16_t mod_counter = 0;
            uint16_t sync_ref = 0;
            uint32_t tick = 0;
            PPQNResolution resolution;
        };
        
        // sync callback data
        SyncCallback * sync_callbacks = nullptr;
        uint8_t sync_callback_size = 0;

        // clock core
        // input/output tick resolution
        PPQNResolution output_ppqn = PPQN_96;
        PPQNResolution input_ppqn = PPQN_24;
        volatile float tempo = 120.0;
        volatile ClockMode clock_mode = INTERNAL_CLOCK;
        uint32_t start_timer = 0;
        bool strict_external_mode = false;
        // syncInternalClockToBeat() state. Only one clock can own the timer: static and
        // not volatile, so it takes no memory if not used. Access it under ATOMIC.
        static uint32_t last_internal_tick_us;
        static int32_t internal_phase_correction_us;
        static int32_t internal_phase_correction_remaining_us;
        static uint16_t internal_phase_slew_ticks_remaining;
        static bool internal_phase_timer_adjusted;

        // strict external mode timer alignment, static for the same reason
        static uint32_t strict_interval_us; // between output ticks, measured from the last pulse
        static uint32_t strict_timer_us;    // running on the timer now, 0 if strict mode didn't set it
        static bool strict_on_pulse;        // the tick of the last pulse is waiting to be played
        static bool strict_skipped;         // timer tick too close to the last pulse already ignored
        static bool strict_aligned;         // timer already aligned to the last pulse
        static bool strict_correcting;      // the interval on the timer is a corrected one

        // output and internal counters, ticks and references
        volatile uint32_t tick = 0;
        volatile uint32_t int_clock_tick = 0;
        uint8_t mod_step_ref = 0;
        uint16_t mod_clock_counter = 0;
        uint16_t mod_clock_ref = 0;

        // external clock control
        volatile uint32_t ext_clock_us = 0;
        // only for platforms with a better clock than micros(), static for the same reason
        static uint32_t ext_clock_timestamp;
        static bool ext_clock_timestamp_valid;
        volatile uint32_t ext_clock_tick = 0;
        volatile uint32_t ext_interval = 0;
        uint8_t phase_lock_quarters = 1;
        volatile uint16_t external_ticks_remaining = 0;
        volatile bool external_clock_stalled = false;
        volatile uint32_t last_accepted_external_interval = 0;

        // debug interrupts overflow
        volatile uint16_t int_overflow_counter = 0;
        volatile uint16_t ext_overflow_counter = 0;

    #ifdef UCLOCK_ENABLE_TRACE
        TraceEvent *trace_events = new TraceEvent[UCLOCK_TRACE_BUFFER_SIZE];
        volatile uint16_t trace_head = 0;
        volatile uint16_t trace_tail = 0;
        volatile uint32_t trace_dropped = 0;
        volatile bool trace_frozen = false;
        bool trace_phase_error_active = false;

        void traceEvent(TraceEventType type, uint8_t track = UINT8_MAX,
                uint32_t step = 0, uint16_t mod_step_counter = 0,
                int8_t shuffle_value = 0, int16_t shuffle_target = -1,
                int32_t value = 0);
    #endif

        uint32_t getExternalClockStallTimeout();
        void handleExternalClock(uint32_t observed_at_us,
                     uint32_t platform_timestamp,
                     bool platform_timestamp_valid);
        void updateExternalTempo(uint32_t interval);
        void setExternalTempo(uint32_t interval);
        bool strictTick();
        bool strictTickDue();
        bool strictPulseWaiting();
        void strictPulse();
        void onSyncTick();
        void phaseSlewTick();
        uint32_t averageExternalInterval();
        void acceptExternalInterval(uint32_t interval);
        void resetExternalClock();
        void alignCounters(uint32_t output_tick);
        void alignClock(uint32_t output_tick);
        void runTickOnPulse();
        bool external_gap = false;
        volatile bool tick_on_pulse = false;
        uint32_t phase_locked_tick = 0;

        // StepSeq extension
        // main stepseq tick processor
        void stepSeqTick();
        void initTracks(uint8_t track_number);
        bool isStepDue(uint8_t track, int8_t offset);
        // stepseq shuffle processor
        bool processShuffle(uint8_t track = 0);
        TRACK_SLOT * tracks = nullptr;
        size_t track_slots_size = 0;

        // external clock bpm read calculus getTempo()
        volatile uint32_t * ext_interval_buffer = nullptr;
        size_t ext_interval_buffer_size = 0;
        uint16_t ext_interval_idx = 0;
};

} } // end namespace umodular::clock

extern umodular::clock::uClockClass uClock;

extern "C" {
    extern volatile uint32_t _millis;
}

#endif /* __U_CLOCK_H__ */
