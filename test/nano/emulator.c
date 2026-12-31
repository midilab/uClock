// Runs firmware.ino on simavr, an ATmega328P emulator, and measures the time uClock takes and
// how far the ticks and steps are from their right place. See test/README.md
//
// emulator <firmware.ino.elf> external|internal <bpm> <seconds>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_elf.h"
#include "sim_interrupts.h"
#include "avr_ioport.h"

#define MHZ 16
#define MAX_EVENTS 200000
#define PULSES_PER_STEP 6
// time to get in sync, not measured: 4 beats
#define WARM_UP_PULSES 96

static avr_t *avr;
static double ticks[MAX_EVENTS], steps[MAX_EVENTS], pulses[MAX_EVENTS];
static int tick_count, step_count, pulse_count;

static double now_us(void)
{
    return (double)avr->cycle / MHZ;
}

static void on_tick(struct avr_irq_t *irq, uint32_t value, void *param)
{
    if (tick_count < MAX_EVENTS)
        ticks[tick_count++] = now_us();
}

static void on_step(struct avr_irq_t *irq, uint32_t value, void *param)
{
    if (step_count < MAX_EVENTS)
        steps[step_count++] = now_us();
}

static avr_irq_t *pin(char port, int number)
{
    return avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(port), number);
}

int main(int argc, char **argv)
{
    elf_firmware_t firmware;
    memset(&firmware, 0, sizeof firmware);
    if (argc < 5 || elf_read_firmware(argv[1], &firmware) != 0) {
        fprintf(stderr, "usage: emulator <firmware.ino.elf> external|internal <bpm> <seconds>\n");
        return 1;
    }
    int internal = strcmp(argv[2], "internal") == 0;
    double bpm = atof(argv[3]);
    double seconds = atof(argv[4]);

    avr = avr_make_mcu_by_name("atmega328p");
    avr_init(avr);
    avr_load_firmware(avr, &firmware);
    avr->frequency = MHZ * 1000000;
    avr->log = LOG_NONE;

    avr_irq_t *clock_input = pin('D', 2);
    avr_raise_irq(clock_input, 0);
    avr_raise_irq(pin('D', 7), internal);
    avr_irq_register_notify(pin('B', 0), on_tick, NULL);
    avr_irq_register_notify(pin('B', 1), on_step, NULL);

    // A0 tells when the setup is done. 0x28 is PORTC
    while (now_us() < 5e6 && !(avr->data[0x28] & 1))
        avr_run(avr);

    double pulse_us = 60e6 / bpm / 24;
    double start = now_us() + 20000;
    double next_pulse = start;
    int input_high = 0;
    int in_interrupt = 0;
    uint64_t first_cycle = avr->cycle, entered = 0, busy = 0, longest = 0;

    while (now_us() < start + seconds * 1e6) {
        if (!internal && !input_high && now_us() >= next_pulse) {
            avr_raise_irq(clock_input, 1);
            input_high = 1;
            if (pulse_count < MAX_EVENTS)
                pulses[pulse_count++] = now_us();
        } else if (input_high && now_us() >= next_pulse + 100) {
            avr_raise_irq(clock_input, 0);
            input_high = 0;
            next_pulse += pulse_us;
        }

        int state = avr_run(avr);
        if (state == cpu_Done || state == cpu_Crashed) {
            printf("FAILED: the firmware crashed at %.0f us\n", now_us());
            return 1;
        }

        int running = avr->interrupts.running_ptr > 0;
        if (running && !in_interrupt)
            entered = avr->cycle;
        if (!running && in_interrupt) {
            uint64_t spent = avr->cycle - entered;
            busy += spent;
            if (spent > longest)
                longest = spent;
        }
        in_interrupt = running;
    }

    printf("CPU time in interrupts: %.1f%%\n", 100.0 * busy / (avr->cycle - first_cycle));
    printf("longest interrupt: %.2f ms\n", (double)longest / MHZ / 1000);

    if (internal) {
        double tick_us = (ticks[tick_count - 1] - ticks[96]) / (tick_count - 97);
        double worst = 0;
        for (int i = 97; i < tick_count; i++)
            worst = fmax(worst, fabs(ticks[i] - ticks[i - 1] - tick_us));
        printf("tempo: %.2f bpm\n", 60e6 / tick_us / 96);
        printf("worst tick: %.3f ms from its place\n", worst / 1000);
        return 0;
    }

    // each step belongs to one pulse of every 6
    double worst = 0;
    int measured = 0, expected = 0;
    for (int p = WARM_UP_PULSES; p < pulse_count; p += PULSES_PER_STEP)
        expected++;
    for (int i = 0; i < step_count; i++) {
        if (steps[i] < pulses[WARM_UP_PULSES] - pulse_us || steps[i] > pulses[pulse_count - 1] + pulse_us / 2)
            continue;
        double nearest = 1e18;
        for (int p = 0; p < pulse_count; p += PULSES_PER_STEP) {
            if (fabs(steps[i] - pulses[p]) < nearest)
                nearest = fabs(steps[i] - pulses[p]);
        }
        worst = fmax(worst, nearest);
        measured++;
    }
    printf("steps: %d of %d\n", measured, expected);
    printf("worst step: %.2f ms from its pulse\n", worst / 1000);
    return measured == expected ? 0 : 1;
}
