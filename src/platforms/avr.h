#include <Arduino.h>

// restores the previous state, so it can be nested or used inside an ISR
#define ATOMIC(X) { uint8_t _uclock_sreg = SREG; cli(); X; SREG = _uclock_sreg; }

// want a different avr clock support?
// TODO: we should do this using macro guards for avrs different clocks freqeuncy setup at compile time
#define AVR_CLOCK_FREQ	16000000

// forward declaration of uClockHandler
void uClockHandler();

// AVR ISR Entrypoint
ISR(TIMER1_COMPA_vect)
{
    uClockHandler();
}

// prescaler in use, as bit shift: 0, 3, 6, 8 and 10 for 1, 8, 64, 256 and 1024
static uint8_t prescaler_shift = 0;

void initTimer(uint32_t init_clock)
{
    ATOMIC(
        // 16bits Timer1 init
        // begin at 120bpm (48.0007680122882 Hz)
        TCCR1A = 0; // set entire TCCR1A register to 0
        TCCR1B = 0; // same for TCCR1B
        TCNT1  = 0; // initialize counter value to 0
        // set compare match register for 48.0007680122882 Hz increments
        OCR1A = 41665; // = 16000000 / (8 * 48.0007680122882) - 1 (must be <65536)
        // turn on CTC mode
        TCCR1B |= (1 << WGM12);
        // Set CS12, CS11 and CS10 bits for 8 prescaler
        TCCR1B |= (0 << CS12) | (1 << CS11) | (0 << CS10);
        prescaler_shift = 3;
        // enable timer compare interrupt
        TIMSK1 |= (1 << OCIE1A);
    )
}

void setTimer(uint32_t us_interval)
{
    // 16bits avr timer setup
    // timer counts for this interval, with the smallest prescaler that fits
    // CS12, CS11 and CS10 bits: 1 to 5 for 1, 8, 64, 256 and 1024 prescalers
    uint32_t ocr = us_interval * (AVR_CLOCK_FREQ / 1000000UL);
    uint8_t tccr = 1;
    uint8_t shift = 0;

    while (ocr >= 65535) {
        // tempo not achiavable
        if (tccr == 5)
            return;
        uint8_t step = tccr < 3 ? 3 : 2;
        ocr >>= step;
        shift += step;
        ++tccr;
    }

    ATOMIC(
        TCCR1B = 0;
        OCR1A = ocr-1;
        // the running tick keeps the time already elapsed, in counts of the new prescaler
        uint32_t elapsed = ((uint32_t)TCNT1 << prescaler_shift) >> shift;
        prescaler_shift = shift;
        // a target already passed is missed, and the timer only gets back to it after
        // counting up to 65535. The tick is late, so make it the next thing to happen
        if (elapsed > ocr-2)
            elapsed = ocr-2;
        if (elapsed != TCNT1)
            TCNT1 = elapsed;
        TCCR1B |= (1 << WGM12);
        TCCR1B |= tccr;
    )
}
