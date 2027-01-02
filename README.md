# uClock - BPM Clock Generator Library

A professional-grade BPM clock generator library for Arduino and PlatformIO, designed for musicians, artists, and engineers creating sequencers, sync boxes, and real-time musical devices. It is built to be multi-architecture, portable, and easy to use within the open-source ecosystem.

## Overview

**uClock** delivers precise, hardware-interrupt-driven clock timing for music and media applications. Whether you're building a MIDI sequencer, modular synthesizer clock, or synchronizing multiple devices, uClock provides the rock-solid timing foundation your project needs.

The library leverages hardware timer interrupts to ensure accurate BPM generation and synchronization, making it suitable for professional music production, live performance, and creative installations.

The absence of real-time features necessary for creating professional-level embedded devices for music and video on open-source community-based platforms like Arduino led to the development of uClock. By leveraging timer hardware interrupts, the library can schedule and manage real-time processing with safe shared resource access through its API.

## Supported Platforms

- **AVR**: ATmega168/328, ATmega16u4/32u4, ATmega2560
- **ARM**: Teensy (all versions), STM32XX, Seeed Studio XIAO M0
- **ESP32**: All ESP32 family boards, on the arduino-esp32 core 3.x or newer
- **RP2040/RP2350**: Raspberry Pico, Pico 2, and compatible boards

## Why uClock?

Open-source platforms like Arduino and PlatformIO traditionally lack the real-time capabilities required for professional music and video applications. uClock bridges this gap by providing:

- **Precise timing** through hardware interrupts
- **Flexible clock resolutions** from 1 to 960 PPQN
- **External sync support** for external sync configurations
- **Shuffle and groove** capabilities for humanized timing
- **Multi-track sequencing** with independent shuffle per track
- **Multiple sync outputs** for different device standards

## Installation

### PlatformIO
1. Open platformio.ini, a project configuration file located in the root of PlatformIO project.
2. Add the following line to the lib_deps option of [env:] section: midilab/uClock@^2.4.0
```ini
[env:...]
lib_deps =
    midilab/uClock@^2.4.0
```
3. Build a project, PlatformIO will automatically install dependencies.

#### From the terminal

You don't need an editor plugin to use PlatformIO. If you don't have the `pio` command, [install it](https://docs.platformio.org/en/latest/core/installation/index.html) with your package manager, or with Python:

```sh
python3 -m venv ~/.platformio-venv
~/.platformio-venv/bin/pip install platformio
export PATH="$HOME/.platformio-venv/bin:$PATH"
```

Create a project with uClock, here for an Arduino Uno:

```sh
mkdir my_clock && cd my_clock
pio project init --board uno --project-option "lib_deps=midilab/uClock@^2.4.0"
```

Write your code on `src/main.cpp`. It is the same of an Arduino sketch, with `#include <Arduino.h>` on the first line. Then compile it, and send it to the board:

```sh
pio run
pio run --target upload
```

To use the version in development instead of the last release, set `lib_deps=https://github.com/midilab/uClock.git#develop`.

You can also compile any of the examples, without creating a project:

```sh
git clone https://github.com/midilab/uClock.git && cd uClock
pio ci --lib . --board uno examples/MidiClock
```

| Board | Options |
|-------|---------|
| Arduino Uno | `--board uno examples/MidiClock` |
| Teensy 4.1 | `--board teensy41 --project-option "build_flags=-DUSB_MIDI_SERIAL" examples/TeensyUsbMasterMidiClock` |
| ESP32-S3 | `--board esp32-s3-devkitc-1 examples/ESP32UartMasterMidiClock` |
| STM32 Blue Pill | `--board bluepill_f103c8 examples/STM32UartMasterMidiClock` |
| Seeed XIAO M0 | `--board seeed_xiao examples/GenericMasterOrExternalSync` |

Raspberry Pico needs the [Arduino-Pico core](https://github.com/earlephilhower/arduino-pico), uClock doesn't compile with the one that PlatformIO uses by default (Mbed):

```sh
pio ci --lib . --board pico \
    --project-option "platform=https://github.com/maxgerhardt/platform-raspberrypi.git" \
    --project-option "board_build.core=earlephilhower" \
    --project-option "platform_packages=framework-arduinopico@https://github.com/earlephilhower/arduino-pico/releases/download/6.5.0/rp2040-6.5.0.zip" \
    examples/GenericMasterOrExternalSync
```

On your own project, put these options on `platformio.ini`.

`pio boards` lists the names of all the others. If the example needs more libraries, add them:

```sh
pio ci --lib . --board uno \
    --project-option "lib_deps=fortyseveneffects/MIDI Library, olikraus/U8g2" \
    examples/AVRUartSlaveMidiClockMonitor
```

### Arduino CLI

The same from the terminal, with the tools of Arduino. If you don't have the `arduino-cli` command, [install it](https://arduino.github.io/arduino-cli/latest/installation/): your system may have it as a package (`brew install arduino-cli`, `pacman -S arduino-cli`), or use its install script:

```sh
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/bin sh
```

Create a project with uClock, here for an Arduino Uno:

```sh
mkdir my_clock && cd my_clock
arduino-cli lib install uClock
```

Write your code on `my_clock.ino`, it is a normal Arduino sketch. Then compile it, and send it to the board. `arduino-cli board list` says the port of a connected one:

```sh
arduino-cli compile --fqbn arduino:avr:uno my_clock
arduino-cli upload --fqbn arduino:avr:uno -p /dev/ttyACM0 my_clock
```

To use the version in development instead of the last release, remove the installed one and clone the repository into the libraries folder of your sketches (`~/Arduino/libraries` on Linux and macOS):

```sh
arduino-cli lib uninstall uClock
git clone https://github.com/midilab/uClock.git ~/Arduino/libraries/uClock
```

You can also compile any of the examples, without creating a project:

```sh
git clone https://github.com/midilab/uClock.git && cd uClock
arduino-cli compile --fqbn arduino:avr:uno --library . examples/MidiClock
```

The examples of the other boards need their core. The ESP32 one is in the index of Arduino already, the others are installed from the address of their maker, once:

```sh
arduino-cli config add board_manager.additional_urls \
    https://www.pjrc.com/teensy/package_teensy_index.json \
    https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json \
    https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json \
    https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
arduino-cli core update-index
```

| Board | Options |
|-------|---------|
| Arduino Uno | `--fqbn arduino:avr:uno examples/MidiClock` |
| Teensy 4.1 | `--fqbn teensy:avr:teensy41:usb=serialmidi examples/TeensyUsbMasterMidiClock` |
| ESP32-S3 | `--fqbn esp32:esp32:esp32s3 examples/ESP32UartMasterMidiClock` |
| STM32 Black Pill | `--fqbn STMicroelectronics:stm32:GenF4:pnum=BLACKPILL_F411CE examples/STM32UartMasterMidiClock` |
| Raspberry Pico | `--fqbn rp2040:rp2040:rpipico examples/GenericMasterOrExternalSync` |
| Seeed XIAO M0 | `--fqbn Seeeduino:samd:seeed_XIAO_m0 examples/GenericMasterOrExternalSync` |

Before the first compile of a board, install its core, for example `arduino-cli core install rp2040:rp2040`. On the Raspberry Pico that core is the [Arduino-Pico](https://github.com/earlephilhower/arduino-pico) one, the only one uClock works with, and no extra options are needed here.

If the example needs more libraries, add them:

```sh
arduino-cli lib install "MIDI Library" "USB-MIDI"
arduino-cli compile --fqbn arduino:avr:uno --library . examples/AVRUartSlaveMidiClockMonitor
```

### Arduino IDE
1. Open your Arduino IDE
2. Select the Library Manager Tab on left side
3. Type "uclock" at the search box
4. Click Install for latest version

## Native Tests

From the library root, with host `gcc` and `g++` available on `PATH`, run:

```sh
pio test -e native
```

See [test/README.md](test/README.md) for all the tests: how each board is tested, the emulator, the timing simulation and the results to expect.

## Core Concepts

### Clock Resolutions (PPQN)

PPQN (Pulses Per Quarter Note) determines the timing resolution of your clock:

- **PPQN_1, 2, 4, 8, 12, 16**: Modular synthesis sync standards
- **PPQN_24**: Standard MIDI sync (24 pulses per beat)
- **PPQN_48**: Common in vintage drum machines
- **PPQN_96**: High-resolution internal clock (default)
- **PPQN_384, 480, 960**: Ultra-high resolution for modern sequencing and DAWs

### Callback Architecture

uClock operates through a callback system that triggers your code at precise intervals:

| Callback | Purpose | Use Case |
|----------|---------|----------|
| `setOnOutputPPQN()` | Main clock pulse | Drive sequencers, process MIDI |
| `setOnStep()` | 16th note intervals | Step sequencers, drum patterns |
| `setOnSync()` | Custom sync outputs | Multiple device sync, modular CV |
| `setOnOutputPPQNEnd()` | End of each tick, after all the callbacks above | Send at once everything queued on the tick |
| `setOnClockStart()` | Clock start event | Initialize sequences, send MIDI start |
| `setOnClockStop()` | Clock stop event | Reset states, send MIDI stop |
| `setOnClockPause()` | Clock pause event | Pause handling |
| `setOnClockContinue()` | Clock continue event | Resume from pause |

## Quick Start

### Basic 96 PPQN Clock

```cpp
#include <uClock.h>

void onPPQNCallback(uint32_t tick) {
    // Called at each clock pulse (default 96 PPQN)
    // Drive your sequencer logic here
}

void setup() {
    // set main clock rate for output(sequencer resolution)
    uClock.setOutputPPQN(uClock.PPQN_96);
    // Configure callbacks
    uClock.setOnOutputPPQN(onPPQNCallback);

    // Set tempo
    uClock.setTempo(120.0);

    // Initialize and start
    uClock.init();
    uClock.start();
}

void loop() {
    // Your main code here
}
```

### Basic MIDI Clock box with External Sync
Send clock message and sync to external midi clock.

```cpp
#include <uClock.h>

// MIDI clock, start and stop byte definitions - based on MIDI 1.0 Standards.
#define MIDI_CLOCK 0xF8
#define MIDI_START 0xFA
#define MIDI_STOP  0xFC

// The callback function called by Clock each Pulse of 24PPQN clock resolution.
void onSync24Callback(uint32_t tick) {
  // Send MIDI_CLOCK to external gears
  Serial.write(MIDI_CLOCK);
}

// The callback function called when clock starts by using Clock.start() method.
void onClockStart() {
  Serial.write(MIDI_START);
}

// The callback function called when clock stops by using Clock.stop() method.
void onClockStop() {
  Serial.write(MIDI_STOP);
}

void setup() {

  // Initialize serial communication at 31250 bits per second, the default MIDI serial speed communication:
  Serial.begin(31250);

  // set main clock rate for output(sequencer resolution)
  uClock.setOutputPPQN(uClock.PPQN_96);
  // set main clock rate for input(expected sync signal rate)
  uClock.setInputPPQN(uClock.PPQN_24);
  
  // Set the callback function for the clock output to send MIDI Sync message based on 24PPQN
  uClock.setOnSync(uClock.PPQN_24, onSync24Callback);
  
  // Set the callback function for MIDI Start and Stop messages.
  uClock.setOnClockStart(onClockStart);
  uClock.setOnClockStop(onClockStop);

  // Inits the clock
  uClock.init();

  // set external clock mode
  uClock.setClockMode(uClock.EXTERNAL_CLOCK);

  // Set the clock BPM to 126 BPM
  //uClock.setTempo(126);
  //uClock.start();
}

void loop() {
  // call clockMe() each time you receive an external clock pulse
  // in this example we set inputPPQN to 24 PPQN
  // wich expects a signal clock rate comming from MIDI device
  // PS: Idealy you should do midi sync with another interruption schema
  // the more code on loop() the less accuracy the MIDI_CLOCK signal reads
  if (Serial.available() > 0) {
    uint8_t midi_byte = Serial.read();
    
    switch (midi_byte) {
        case MIDI_CLOCK:
            uClock.clockMe();
            break;
    
        case MIDI_START:
            uClock.start(); 
            break;
    
        case MIDI_STOP:
            uClock.stop();
            break;
    }
  }
}
```

## Advanced Features

### Resetting to a Musical Position

`bool resetCountersToPosition(uint32_t output_tick)` resets clock history and
aligns the output, input, sync and step counters to a supplied position. Units
are ticks at `getOutputPPQN()`, not MIDI-clock ticks or sixteenth-note steps.
For example, at 96 output PPQN, `resetCountersToPosition(8 * 4 * 96)` positions
the clock at the start of zero-based bar 8 in 4/4 time.

Configure the resolutions, callbacks and tracks and call `init()` first. The
method returns `false` without changing counters if the required divisors have
not been initialized. Validation and counter updates run in one atomic section.
The clock mode, tempo and transport state are preserved; callbacks are not
invoked by the reset itself. The next output tick uses the supplied position,
and sync/step callbacks retain their fractional phase when the position is not
on one of their boundaries. External authorization, interval history, phase
correction and pending shuffle state are cleared, just as with `resetCounters()`.
In strict external mode a fresh pulse is required before output resumes.

The existing no-argument `resetCounters()` still resets to zero. This API does
not define song/phrase length or alter application notes, patterns or seeds;
the application must release any held notes as appropriate before repositioning.

### Restarting While Playing

With `resetPosition()` the position goes back to 0 and the clock keeps playing, with no gap and in sync with the external clock. Use it to restart a pattern at the next bar, or for a reset input on a modular setup:

```cpp
volatile bool restart = false;

// uClock.setOnSync(uClock.PPQN_1, onBeat);
void onBeat(uint32_t tick) {
    // first beat of the bar, on 4/4
    if (restart && tick % 4 == 0) {
        restart = false;
        uClock.resetPosition();
    }
}
```

- It can be called from any of the tick callbacks: the tick that is playing becomes tick 0, and what was already played on it is not played again. Outside of them, the next tick is the one that becomes tick 0.
- On each tick the callbacks are called in this order: `setOnSync()`, `setOnStep()`, `setOnOutputPPQN()` and `setOnOutputPPQNEnd()`. The ones after yours already get the new position, so from `setOnSync()`, as above, that same tick plays step 0. From the last two, the step of that tick was already played with its old number, and the next one is step 1.
- Call it on a beat. The sync outputs and the external pulses keep their places in time, so in the middle of a beat they would not match the new position.
- `resetCounters()` is not for this: it also forgets the external clock, and called while playing it leaves the sync outputs out of place.
- `UCLOCK_HAS_RESET_POSITION` is defined if the version of uClock has it.

### RP2040 Timer Updates

The RP2040 adapter keeps one repeating alarm for the clock. Period changes update
its delay atomically without cancelling or allocating alarms, including changes
made from a clock callback. The already-scheduled deadline is retained; subsequent
repeats use the new period. This avoids exhausting the shared SDK alarm pool while
cancelled entries are awaiting IRQ cleanup. Initial allocation failure is reported
with `panic()` rather than leaving playback silently without a timer.

Run `python3 test/test_rp2040_timer.py` for the hardware-free adapter regression.
It covers rapid updates with IRQs masked, updates from inside a callback,
slower-rate recovery, interrupt-state restoration and failed initialization.

### Multiple Sync Outputs

Generate different clock resolutions simultaneously for various devices:

```cpp
#include <uClock.h>

#define SYNC_OUT_PIN 8
#define MIDI_CLOCK_BYTE 0xF8

void onSync1(uint32_t tick) {
    // Send modular sync (1 pulse per quarter note)
    triggerModularPulse();
}

void onSync2(uint32_t tick) {
    // Send Pocket Operators sync (2 pulse per quarter note)
    triggerPocketOperatorsPulse();
}

void onSync24(uint32_t tick) {
    // Send MIDI clock (24 PPQN)
    Serial.write(MIDI_CLOCK_BYTE);
}

void onSync48(uint32_t tick) {
    // Send 48 PPQN for vintage gear like Korg DIN Sync 48
    digitalWrite(SYNC_OUT_PIN, !digitalRead(SYNC_OUT_PIN));
}

void setup() {    
    // set main clock rate for output(sequencer resolution)
    uClock.setOutputPPQN(uClock.PPQN_96);
    // set sync callbacks
    uClock.setOnSync(uClock.PPQN_1, onSync1);
    uClock.setOnSync(uClock.PPQN_2, onSync2);
    uClock.setOnSync(uClock.PPQN_24, onSync24);
    uClock.setOnSync(uClock.PPQN_48, onSync48);
    // do only init after all setup is done
    uClock.init();
    
    // Set the clock BPM to 126 BPM
    uClock.setTempo(126);
    uClock.start();
}

void loop() {
    // Your main code here
}
```

**Available Sync Resolutions**: any Clock Resolution (PPQN) that divides `setOutputPPQN()` evenly. At 96 PPQN output that is all of them up to 96. At 960, all but 384. The ones that can't be played right are ignored, so call `setOutputPPQN()` before `setOnSync()`.

**ESP32**: call `setOnSync()` before `start()`. The clock runs on its own task there, and could read the sync outputs while they are changing.

### Step Sequencer Extension

uClock includes a built-in extension specifically designed for creating step sequencers for synthesizers and drum machines. The extension provides multi-track support with independent per-track control, making it ideal for building complete rhythm machines and melodic sequencers.

#### Features

**Current Features**:
- ✅ **16th note orientation**: Natural step sequencer workflow
- ✅ **Multi-track support**: Independent sequences with individual callbacks
- ✅ **Per-track shuffle**: Each track can have its own groove templatexs

**Roadmap**:
- 🔄 **Per-track shift**: Offset patterns in time (coming soon)
- 🔄 **Per-track direction**: Forward, reverse, ping-pong playback (coming soon)

```cpp
#include <uClock.h>

#define MAX_STEPS 16
//#define TRACK_NUMBER 8

// a pattern example for drums mainly
uint8_t pattern[MAX_STEPS] = {1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0,0};

// Called every 16th note
// not dependent on internal or external clock resolution
// single track callback(doesn't mean you can't code a multirack sequencer here)
void onStepCallback(uint32_t step) {
    if (pattern[step % MAX_STEPS])
        playNote();
}

// the multirack callback 
//void onStepCallback(uint32_t step, uint8_t track) {
//}

void setup() {
    // Configure callbacks
    uClock.setOnStep(onStepCallback);
    // with multitrack support?
    //uClock.setOnStep(onStepCallback, TRACK_NUMBER);
    
    uClock.init();
    
    // Set the clock BPM to 126 BPM
    uClock.setTempo(126);
    uClock.start();
}

void loop() {
    // Your main code here
}
```

### Shuffle and Groove

Add humanization and swing to your sequences with shuffle support. Re-create timeless groove signatures of legends like MPC60 or TR-909, or experiment with your own custom groove templates.

#### How Shuffle Works

![Ableton Shuffle Example](https://raw.githubusercontent.com/midilab/uclock/main/doc/shuflle-example.gif)

Shuffle operates by shifting individual steps earlier or later in time, along with adjusting note lengths to maintain musical coherence. As shown in the Ableton example above:

- **Positive shuffle values**: Delay the note trigger and shorten note length (to avoid overlapping with the next note)
- **Negative shuffle values**: Trigger the note earlier and extend note length (filling the time gap)
- **Zero values**: Play straight with no shuffle effect

This is the fundamental principle behind groove templating in step sequencers. Each 16th note step can be individually time-shifted to create swing, shuffle, or completely custom rhythmic feels.

#### Technical Specifications

**Shuffle templates are PPQN-dependent**: The range of shuffle values depends on your output resolution:

```cpp
// Shuffle range calculation - in ticks
min_shuffle = -(output_ppqn/4) + 1
max_shuffle = +(output_ppqn/4) - 1

// Example with PPQN_96 (default)
// Range: -23 to +23 ticks per step
```

The values are stored in 8 bits, so above 480 PPQN they are also limited to -128 to +127. Values out of the range of your output resolution are played as the closest limit.

**Template Size Configuration**: Adjust in `uClock.h` if needed:

```cpp
#define MAX_SHUFFLE_TEMPLATE_SIZE   16
```

Modify this value to support longer patterns (memory permitting) or reduce it to save memory if you only need simpler grooves.

MPC60 Groove implementation example based on [Roger Linn Groove Magic Interview](https://www.attackmagazine.com/features/interview/roger-linn-swing-groove-magic-mpc-timing/)

```cpp
#include <uClock.h>

#define TRACKS_SIZE 8

// The shuffle effect is applied transparently for shuffled steps
void onStepCallback(uint32_t step, uint8_t track) {
    // get the length diff to apply to current shuffled step length
    // if the step is not shuffled, then shuffle_len == 0
    int16_t shuffle_len = uClock.getShuffleLength(track);
    // sequencer procesing...
    // ...
    uint8_t step_len = getNoteLength(step, track);
    step_len += shuffle_len;
    // use step_len as the new length of note for this step
    // ...
}

// no multirack support gives you a global shuffle flavor
//void onStepCallback(uint32_t step) {
//}

void setup() {
    // MPC60 groove signature (Same used for TR909)
    // Based on Roger Linn Groove Magic Interview
    // Internal clock: 96 PPQN
    // Each step is 24 ticks long
    uint8_t current_shuffle = 0;
    int8_t shuffle_50[2] = {0, 0};
    int8_t shuffle_54[2] = {0, 2};
    int8_t shuffle_58[2] = {0, 4};
    int8_t shuffle_62[2] = {0, 6};
    int8_t shuffle_66[2] = {0, 8};
    int8_t shuffle_71[2] = {0, 10};
    int8_t shuffle_75[2] = {0, 12};
    String shuffle_name[7] = {"50%", "54%", "58%", "62%", "66%", "71%", "75%"};
    int8_t* shuffle_templates[7] = {shuffle_50, shuffle_54, shuffle_58, shuffle_62, shuffle_66, shuffle_71, shuffle_75};
    
    // set main clock rate for output(sequencer resolution) and input(expected sync signal)
    uClock.setOutputPPQN(uClock.PPQN_96);
    // the second argument of setOnStep is used to request multitrack support
    // multitrack individual shuffle support for this example
    uClock.setOnStep(onStepCallback, TRACKS_SIZE);
    // global shuffle? no need to multitrack handle of step sequencer extension
    // set the callback without second param
    //uClock.setOnStep(onStepCallback);
    
    uClock.init();
    
    // set a template for shuffle for specific tracks: template, size of the template, track
    uClock.setShuffleTemplate(shuffle_templates[current_shuffle], 2, 0);
    uClock.setShuffleTemplate(shuffle_templates[current_shuffle], 2, 1);
    uClock.setShuffleTemplate(shuffle_templates[current_shuffle], 2, 2);
    uClock.setShuffleTemplate(shuffle_templates[current_shuffle], 2, 3);
    // if no multirack support set on setOnStep() then the suffle is global
    //uClock.setShuffleTemplate(shuffle_templates[current_shuffle], 2);
    // enable/disable shuffle for specific tracks
    uClock.setShuffle(true, 0);
    uClock.setShuffle(true, 1);
    uClock.setShuffle(true, 2);
    uClock.setShuffle(true, 3);
    
    uClock.start();
}
```

#### Shuffle API Reference

```cpp
// Enable/disable shuffle for a track
void setShuffle(bool active, uint8_t track = 0);

// Check if shuffle is active
bool isShuffled(uint8_t track = 0);

// Set shuffle pattern size (max 16 steps)
void setShuffleSize(uint8_t size, uint8_t track = 0);

// Set individual shuffle values
void setShuffleData(uint8_t step, int8_t tick, uint8_t track = 0);

// Set complete shuffle template
void setShuffleTemplate(const int8_t* shuff, uint8_t size, uint8_t track = 0);

// Get shuffle offset for note length compensation, 0 if shuffle is off
int16_t getShuffleLength(uint8_t track = 0);

// Get the shuffle offset of any step, in ticks
int8_t getShuffleOffset(uint32_t step, uint8_t track = 0);
```

**Shuffle Values**:
- Range: `-(output_ppqn/4)+1` to `+(output_ppqn/4)-1` ticks
- Negative values = play earlier
- Positive values = delay
- Zero = no shuffle (straight timing)
- Steps never cross: one that should play before the step that comes before it, like the second one of `{12, -12}` at 96 PPQN, plays right after it

### External Sync and Phase Lock

Fine-tune synchronization with external clocks:

```cpp
void setup() {
    // sets external clock
    uClock.setClockMode(uClock.EXTERNAL_CLOCK);
    // get back to internal clock
    //uClock.setClockMode(uClock.INTERNAL_CLOCK);

    // Lock phase every N quarters (default: 1)
    // Higher values = looser sync but more stable
    // Lower values = tighter sync but may jitter
    uClock.setPhaseLockQuartersCount(1);

    // Smooth tempo reading for uClock.getTempo()
    // Buffer size: 1-254 (larger = smoother but slower lock time response)
    // The higher the value the longer it takes to sync getTempo() value to actual tempo
    // PS: on non-strict mode it is for getTempo() value only, it does not affect the main clock.
    // on strict mode, with inputs of 24 PPQN or more, it also makes the ticks between pulses more even
    uClock.setExtIntervalBuffer(64);
}
```

#### Non-Strict or Strict: which one to pick?

There are two ways to sync with an external clock:

- **Non-strict** (default): uClock *follows* the external clock. It has its own clock running, always corrected to match the tempo and the phase of the external one. If the external clock goes away, it keeps playing.
- **Strict** (optional): uClock *obeys* the external clock. Each pulse plays its own tick right away and allows only the ticks up to the next pulse. If the external clock stops, uClock waits for it, and goes on from the same position when it is back.

| You need | Pick |
|----------|------|
| Modular/analog clocks, or any input below 24 PPQN | Strict |
| Steps exactly on the pulses, even when the tempo changes a lot | Strict |
| To stop when the clock stops, without a stop message | Strict |
| To keep playing if the clock is lost, like a cable pulled out on stage | Non-strict |
| Smooth shuffle, fast sync outputs or modulation from a clock with a lot of jitter | Non-strict |
| The smallest sketch | Non-strict |
| MIDI clock (24 PPQN) from a stable source | Both work well |

```cpp
uClock.init();
// set a tempo close to the external clock one, if you know it. This needs to be done
// before setClockMode(), the tempo can't be changed on external mode
uClock.setTempo(126);
uClock.setStrictExternalMode(true); // default: false
uClock.setClockMode(uClock.EXTERNAL_CLOCK);
```

##### Timing

How far a step can be from its right place, worst case in milliseconds:

| External clock | Input | Non-strict | Strict |
|----------------|-------|------------|--------|
| Steady | 24 PPQN | 0.05 | 0.00 |
| | 4 PPQN | 0.3 | 0.00 |
| | 1 PPQN | 1.4 | 0.07 |
| Tempo going up 50% along 32 beats | 24 PPQN | 0.3 | 0.00 |
| | 4 PPQN | 8 | 0.00 |
| | 1 PPQN | 88 | 8 |
| Sudden tempo jump of 50% | 24 PPQN | 9 | 0.00 |
| | 4 PPQN | 55 | 28 |
| | 1 PPQN | 221 | 139 |
| 1 ms of jitter | 24 PPQN | 1.9 | 1.0 |
| 3 ms of jitter | 24 PPQN | 5.5 | 3.0 |
| 6 ms of jitter | 24 PPQN | 18 | 7 |

On a sudden jump below 24 PPQN no mode can know the new tempo before the next pulse. To be back at less than 5 ms from the right place, strict needs up to 1 beat at 4 PPQN and 2 beats at 1 PPQN, and non-strict up to 10 and 58 beats.

How uneven the distance between two ticks can be, worst case in milliseconds, with a 24 PPQN input. This is what you hear on shuffle, fast sync outputs and everything done on `setOnOutputPPQN()`:

| External clock | Non-strict | Strict | Strict with `setExtIntervalBuffer(24)` |
|----------------|------------|--------|----------------------------------------|
| Steady | 0.00 | 0.01 | 0.01 |
| 1 ms of jitter | 0.3 | 2.6 | 1.0 |
| 3 ms of jitter | 0.9 | 5.2 | 3.1 |
| 6 ms of jitter | 2.0 | 10 | 6.1 |

Below 24 PPQN the buffer makes no difference on the ticks of strict mode.

Beats needed to have the steps less than 5 ms from their right place, after the first pulse:

| Input | Non-strict | Non-strict, tempo set before | Strict | Strict, tempo set before |
|-------|------------|------------------------------|--------|--------------------------|
| 24 PPQN | less than 1 | less than 1 | right away | right away |
| 4 PPQN | 8 | 3 | less than 1 | right away |
| 1 PPQN | 52 | 5 | 2 | right away |

##### When something goes wrong

| External clock | Non-strict | Strict |
|----------------|------------|--------|
| Stops for 3 seconds and is back | Plays 13 to 34 steps alone, then jumps back to the position of the external clock | Waits, and goes on from the same step |
| Never comes back | Plays forever at the last tempo | Silence |
| Loses a pulse | One pulse late for each one lost | One pulse late for each one lost, with a gap in the ticks |

If your external clock sends a stop message, as MIDI does, call `uClock.stop()` when you receive it on both modes.

##### Cost

Measured on an Arduino Nano, with a 24 PPQN clock at 120 bpm:

| | Non-strict | Strict |
|---|------------|--------|
| Flash | - | +3314 bytes |
| RAM | - | +16 bytes |
| CPU time used by uClock | 2.6% | 3.2% |
| Longest time in a single interrupt | 0.30 ms | 0.34 ms |

##### Notes about strict mode

- It is a new feature, optional, and still not tested by many people on real hardware. If you use it, please [tell us](https://github.com/midilab/uClock/issues) how it goes with your board and clock source.
- The tick of each pulse is played inside `clockMe()`, so your callbacks can run from the place where you call it: your interrupt or your `loop()`. On ESP32 they always run on the uClock task. On non-strict mode this happens only with the first pulses, while it gets in sync.
- `setPhaseLockQuartersCount()` has no effect, each pulse is already a phase lock.
- Jitter of the external clock goes directly to your ticks. If your source is not stable, use `setExtIntervalBuffer()` or non-strict mode.
- `isExternalClockStalled()` tells if uClock is waiting for the external clock.

##### How it was measured

The timing numbers are from a simulation of the real uClock code against a perfect clock, not from real boards: 2352 runs with external clocks of 90, 120 and 174 bpm, different positions of the timer when the first pulse arrives, 16 different random sequences of jitter, and the two kinds of hardware timers uClock supports. Each number is the worst of all runs, with the tempo set before as on the example above. 1 ms of jitter means that each pulse arrives from 0 to 1 ms late, at random. Steps are 16th notes at 96 PPQN output.

The Nano numbers are from the compiled firmware running on an ATmega328P emulator. On it, a step is out up to 0.35 ms after its pulse on strict mode, the time needed to process it.

You can run both yourself, see [test/README.md](test/README.md).

#### Pulses processed late: clockMeAt()

`clockMe()` takes the time of the pulse from the moment you call it. If your pulses wait for something before you process them, like a busy `loop()`, a queue or a USB packet, that wait turns into jitter. If you know when the pulse really arrived, tell it to uClock with `clockMeAt()`:

```cpp
volatile uint32_t pulse_at = 0;
volatile bool pulse_pending = false;

// interrupt of the clock input pin
void onClockPin() {
    pulse_at = micros();
    pulse_pending = true;
}

void loop() {
    if (pulse_pending) {
        // the interrupt can't change it while we read
        noInterrupts();
        uint32_t observed_at = pulse_at;
        pulse_pending = false;
        interrupts();
        uClock.clockMeAt(observed_at); // time in micros()
    }
    // ...
}
```

This example keeps only the last pulse. If your `loop()` can take longer than the time between two pulses, use a queue to not lose any.

In a simulation with a 24 PPQN clock at 120 bpm, and pulses processed from 0 to 4 ms late:

| | Worst step, non-strict | Worst step, strict | `getTempo()` |
|---|------------------------|--------------------|--------------|
| `clockMe()` | 7.3 ms | 4 ms | 100.7 to 148.5 |
| `clockMeAt()` | 0.05 ms | 4 ms | 120.0 |

On strict mode a step on a pulse can't be played before the pulse is processed, so only the tempo gets better.

#### State of the external clock

Useful to show the sync state on a display, or to decide what to do when the clock is lost:

```cpp
// time since the last pulse, in microseconds. 0 if there was none
uint32_t getExternalClockPulseAge();
// last interval between two pulses used for the tempo, in microseconds
uint32_t getLastAcceptedExternalInterval();

// strict mode only
bool isStrictExternalMode();
bool isExternalClockStalled();        // waiting for the external clock
uint16_t getExternalTicksRemaining(); // ticks still allowed by the last pulse
```

#### Following MIDI Song Position Pointer

Song Position is sent in 16th notes and is followed by a Continue message:

```cpp
uint32_t song_position = 0;

void onMidiSongPosition(uint16_t beats) {
    song_position = (uint32_t)beats * (uClock.getOutputPPQN() / 4);
}

void onMidiContinue() {
    uClock.start();
    uClock.resetCountersToPosition(song_position);
}
```

### Aligning the Internal Clock to a Beat

With `syncInternalClockToBeat()` you tell uClock that a beat just happened, and the internal clock moves its own beat to that place. Use it to nudge uClock to a DJ set, a tap button or a beat detector, without going to external mode:

```cpp
void onTapButton() {
    // time of the beat, in micros()
    uClock.syncInternalClockToBeat(micros());
}
```

- The time can be a bit in the past, as the one you save on an interrupt. Up to one beat is fine.
- The correction goes to the nearest beat and is spread along one whole beat, so there is no jump and no step is skipped or repeated.
- Only the position changes, not the tempo. Use `setTempo()` for that.
- It works only on internal mode with the clock running, otherwise it returns `false`.
- `getInternalPhaseCorrectionUs()` tells the size of the last correction, and `getInternalPhaseSlewTicksRemaining()` how many ticks are left to finish it.

## Configuration API

### Clock Control

```cpp
// Set internal tempo (1-500 BPM)
void setTempo(float bpm);

// Get current tempo (works with external sync too)
float getTempo();

// Clock transport control
void start();        // Start clock
void stop();         // Stop clock
void pause();        // Toggle pause/continue

// Clock mode
void setClockMode(ClockMode mode);
ClockMode getClockMode();
// Modes: INTERNAL_CLOCK, EXTERNAL_CLOCK
```

### Resolution Configuration

```cpp
// Set main output resolution
void setOutputPPQN(PPQNResolution resolution);

// Set expected input resolution (external sync)
void setInputPPQN(PPQNResolution resolution);

// Available resolutions:
// PPQN_1, PPQN_2, PPQN_4, PPQN_8, PPQN_12, PPQN_16, PPQN_24
// PPQN_48, PPQN_96, PPQN_384, PPQN_480, PPQN_960

// Get the main output resolution
PPQNResolution getOutputPPQN();
```

**Important**: `inputPPQN` and all the `setOnSync()` resolutions have to divide `outputPPQN` evenly. A change that breaks this is ignored, the last value stays. Use `getOutputPPQN()` to check it.

Both can be changed while playing: tempo and position are kept.

### Timing Utilities

```cpp
// Convert BPM to microseconds
uint32_t bpmToMicroSeconds(float bpm);

// Elapsed time functions
uint8_t getNumberOfSeconds(uint32_t time);
uint8_t getNumberOfMinutes(uint32_t time);
uint8_t getNumberOfHours(uint32_t time);
uint8_t getNumberOfDays(uint32_t time);

// Timers
uint32_t getNowTimer();
uint32_t getPlayTime();
```

## Software Timer Mode

For unsupported boards or to avoid interrupt conflicts, uClock can run in software mode:

**Automatic Fallback**: Activates automatically on unsupported boards

**Manual Activation**: Define `USE_UCLOCK_SOFTWARE_TIMER` build flag

```cpp
void loop() {
    // REQUIRED in software timer mode
    uClock.run();

    // Part of your code here
    // ...
    
    // Call run() frequently for best accuracy
    uClock.run();

    // Other parts of your code here
    // ...

    uClock.run();
}
```

⚠️ **Note**: Software timer mode provides less accurate timing than hardware interrupts.

A slow `loop()` makes the ticks late, but not the tempo: the ticks that are due are played on the next `run()`, up to 64 of them. If uClock is behind more than that it starts again from now. Change this limit with the `UCLOCK_SOFTWARE_MAX_CATCH_UP` build flag.

#### Playing ahead of time

If your output can be scheduled, like MIDI messages with a timestamp, you can remove the jitter of your `loop()`. Ask for the ticks a bit earlier, and use `getTickDueMicros()` to know when each one should be heard:

```cpp
void onSync24Callback(uint32_t tick) {
    // sendAt() is your own function
    sendAt(uClock.getTickDueMicros(), 0xF8);
}

void loop() {
    // play now everything due on the next 5 ms
    uClock.run(micros() + 5000);
}
```

Use a lookahead longer than the slowest turn of your `loop()`. With hardware timers `getTickDueMicros()` is the same as `micros()`.

## Migration Guide (v1.x → v2.4)

### Breaking Changes

| Old API (v1.x) | New API (v2.3+) |
|----------------|-----------------|
| `setClock96PPQNOutput()` | `setOnOutputPPQN()` |
| `setClock16PPQNOutput()` | `setOnStep()` |
| `setOnClockStartOutput()` | `setOnClockStart()` |
| `setOnClockStopOutput()` | `setOnClockStop()` |
| `setOnSync24()` | `setOnSync(uClock.PPQN_24, onSync24)` |
| `setOnSync48()` | `setOnSync(uClock.PPQN_48, onSync48)` |
| `setOnSyncXX()` | `setOnSync(uClock.PPQN_XX, onSyncXX)` |

### Resolution Changes

v2.0 introduces flexible PPQN configuration. If you relied on the old 96 PPQN default:

```cpp
// Old (implicit 96 PPQN)
uClock.setClock96PPQNOutput(callback);

// New (explicit configuration)
uClock.setOutputPPQN(uClock.PPQN_96);
uClock.setOnOutputPPQN(callback);
```

### Tick Counting

If you used `setClock16PPQNOutput()` (16th notes), simply replace with `setOnStep()` - no other changes needed.

If you relied on specific tick values from `setClock96PPQNOutput()`, verify your timing calculations match your chosen PPQN resolution.

### Upgrading from v2.3 to v2.4

Nothing was removed from the API, your v2.3 sketches should compile without changes. What you may notice:

- **External sync is not ahead of the clock anymore.** v2.3.0 was playing around 13 ms early with a 24 PPQN clock at 120 bpm, and more with slower ones. If you added an offset to compensate for it, on your sketch or on your DAW, remove it.
- **The default external sync waits for the first pulses.** Until it knows the tempo, 4 pulses, it doesn't play ahead of the external clock. After that it keeps playing alone if the clock is lost, as before.
- **Strict external mode** is new and optional, see [which one to pick](#non-strict-or-strict-which-one-to-pick).
- **Memory:** only the features you use are linked. The basic clock is smaller, but the step sequencer, shuffle and sync outputs take a bit more than on v2.3.0. See [Memory Usage](#memory-usage).
- **Resolutions that can't be played right are ignored:** the input and sync ones have to divide the output one evenly. Before, 384 from 960 PPQN was accepted and played at 480.
- `getShuffleLength()` returns `int16_t`, the old type was too small above 96 PPQN. It is 0 after turning shuffle off.
- `STOPED` is now `STOPPED`, the old name still works.

## Examples

Complete examples are available in the `examples/` directory:

- **MidiClock**: MIDI clock box, for AVR boards
- **GenericMasterOrExternalSync**: internal clock or external sync from a digital pin, for any board
- **AcidStepSequencer**: TB-303 style step sequencer engine, with user interface
- **AVRUartSlaveMidiClockMonitor**: follows a MIDI clock and shows the tempo on an OLED display
- **LeonardoUsbSlaveMidiClockMonitor**: the same, with USB MIDI on Leonardo and Pro Micro
- **TeensyUsbMasterMidiClock**, **TeensyUsbSlaveMidiClock**, **TeensyUsbSlaveMidiClockMonitor**: USB MIDI on Teensy
- **ESP32UartMasterMidiClock**, **STM32UartMasterMidiClock**: serial MIDI clock
- **RP2040UsbUartMasterClock**: USB and serial MIDI clock on Raspberry Pico
- **XiaoUsbMasterMidiClock**: USB MIDI clock on Seeed Studio XIAO M0

## Technical Details

### Memory Usage

You only pay for the features you use, there is nothing to configure. Optional features are linked into your sketch only if you call the function that sets them up, everything else is removed at build time.

Measured on an Arduino Nano, with Arduino IDE default options:

| Feature | Used when you call | Flash | RAM | Heap |
|---------|--------------------|-------|-----|------|
| Internal and external clock, `setOnOutputPPQN()` | always | 5100 | 99 | - |
| Step sequencer | `setOnStep()` | +1666 | +12 | 29 per track |
| Shuffle | `setShuffle()` | +614 | +4 | - |
| Sync outputs | `setOnSync()` | +1560 | +12 | 14 per output |
| Strict external mode | `setStrictExternalMode()` | +3314 | +16 | - |
| Sync internal clock to a beat | `syncInternalClockToBeat()` | +1080 | +13 | - |
| Smooth external tempo reading | `setExtIntervalBuffer()` | +1486 | +12 | 4 per interval + 2 |

Around 600 bytes of flash and 10 bytes of RAM are the memory allocator, shared by step sequencer, sync outputs and interval buffer, so using them together takes less than the sum.

Tips for small boards:
- Call these functions only if you need them. An unused `setStrictExternalMode(false)` still links the feature.
- Without LTO (some third party AVR cores have it disabled by default) flash is still reduced, but RAM is not. Enable it on your board menu if available.

### Debug Trace

To find timing problems on your project, uClock can record its internal events: pulses, tempo changes, phase corrections, steps played, clock lost and back. It is off by default and takes no memory. Turn it on with build flags, for example on PlatformIO:

```ini
build_flags =
    -DUCLOCK_ENABLE_TRACE
    -DUCLOCK_TRACE_BUFFER_SIZE=128
```

Each event takes around 36 bytes, and the default buffer has 1024 events (36 KB), so set a size that fits on your board. A board that can't allocate the buffer only counts the events as dropped.

```cpp
#ifdef UCLOCK_ENABLE_TRACE
void printTrace() {
    umodular::clock::uClockClass::TraceEvent event;
    while (uClock.popTraceEvent(event)) {
        Serial.print(event.timestamp_us);
        Serial.print(" type: ");
        Serial.print(event.type); // see TraceEventType on uClock.h
        Serial.print(" tick: ");
        Serial.print(event.tick);
        Serial.print(" value: ");
        Serial.println(event.value);
    }
}
#endif
```

The recording freezes when a serious problem is found, to keep the events that came before it. Check it with `isTraceFrozen()` and start again with `clearTrace()`. `getTraceDroppedCount()` tells how many events were lost because the buffer was full.

### Concurrency Safety

uClock operates at interruption or thread(when available) level, wich means your microcontroller will be executing uClock callbacks processing detached from your main `loop()` code, that creates a concurrency programming context where you need to properly protect read and write access to any shared resource between uClock callback code and `loop()` code.

All clock operations that involve shared variables or resources use atomic operations to ensure concurrency-safe access between interrupt/threads contexts and your main `loop()` code.

* interruption/thread: Depending on micrcontroller platform we levarage a FreeRTOS implementation when multi core available. In this scenario, a threaded context will be used for callbacks instead of interruption.

#### Understanding Shared Resources

**What are shared variables or resources?**

Any data that is accessed both inside uClock callbacks (which run in interrupt/thread context) and inside your `loop()` function (which runs in the main program context) is considered a shared resource.

**Examples of shared resources:**
- Pattern data arrays modified in `loop()` and read in `onStepCallback()`
- Sequencer state variables (mute, arp, etc.) modified in `loop()` and read in `onStepCallback()`
- MIDI buffers or output queues used in `loop()` and `onStepCallback()`

#### Safe Modification Using ATOMIC

uClock doesn't export any macro for this, so copy this one to the top of your sketch. It works on all supported boards:

```cpp
#if defined(ARDUINO_ARCH_ESP32)
  // callbacks run on a task, at the same time as loop() on boards with two cores
  portMUX_TYPE sketch_lock = portMUX_INITIALIZER_UNLOCKED;
  #define ATOMIC(...) { portENTER_CRITICAL(&sketch_lock); __VA_ARGS__; portEXIT_CRITICAL(&sketch_lock); }
  #define ATOMIC_CALLBACK(...) ATOMIC(__VA_ARGS__)
#else
  // callbacks run on an interrupt: loop() can't stop them, but they can stop loop()
  #define ATOMIC(...) { noInterrupts(); __VA_ARGS__; interrupts(); }
  #define ATOMIC_CALLBACK(...) { __VA_ARGS__; }
#endif
```

Use `ATOMIC()` on `loop()`, and `ATOMIC_CALLBACK()` inside the uClock callbacks. The second one makes a difference only on ESP32, where both sides need the lock.

When modifying shared variables from your main code, always use the `ATOMIC()` macro:

```cpp
void onStepCallback(uint32_t step) {
    // Read pattern state in interrupt context
    if (!sequencer.mute) {
        playNote();
    }
}

// Example: Safely updating sequencer state from user input
void loop() {
    if (buttonPressed()) {
        uint8_t mute = readButton();
        
        ATOMIC(
            sequencer.mute = mute;
        )
    }
}
```
```cpp
// Example: Safely modifying pattern data
uint8_t pattern[16] = {1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0,0};

void onStepCallback(uint32_t step) {
    // Read pattern in interrupt context
    if (pattern[step % 16]) {
        playNote();
    }
}

void loop() {
    if (userEditedPattern()) {
        // Safely modify from main loop
        ATOMIC(
            pattern[4] = 1;
            pattern[8] = 0;
        )
    }
}
```

#### When to Use ATOMIC

**You MUST use ATOMIC when:**
- Modifying variables at `loop()` that are read inside uClock callbacks
- Updating multiple related variables that must change together atomically at `loop()`
- Writing or Reading variables that are `volatile` (often used with interrupts/threads) at `loop()`

**You DON'T need ATOMIC when:**
- Coding inside any uClock callback, except on ESP32: use `ATOMIC_CALLBACK()` there for variables that have to change together, or that are modified on both sides
- Using uClock's built-in methods like `setTempo()`, `start()`, `stop()` (all uClock public API are already protected)

Set your callbacks (`setOnStep()`, `setOnSync()` and the others) before `start()`. On ESP32 `setOnSync()` is not safe while playing.

#### Built-in Thread Safety

uClock's API methods are already interrupt/thread-safe and handle atomic operations internally:
```cpp
// These are SAFE to call from loop() without ATOMIC
uClock.setTempo(120.0);
uClock.start();
uClock.stop();
uClock.pause();
uClock.setShuffle(true, 0);
uClock.setShuffleTemplate(template, 16, 0);
```

#### Common Pitfalls

**❌ Wrong - Race condition:**
```cpp
uint8_t stepCount = 0;

void onStepCallback(uint32_t step) {
    stepCount++;  // Modified in interrupt/thread context
}

void loop() {
    if (stepCount >= 16) {  // Read in main loop - NOT ATOMIC!
        stepCount = 0;      // Modified in main loop - DANGER!
        doSomething();
    }
}
```

**✅ Correct - Atomic access:**
```cpp
volatile uint8_t stepCount = 0;

void onStepCallback(uint32_t step) {
    ATOMIC_CALLBACK(
        stepCount = stepCount + 1;  // Modified in interrupt/thread context
    )
}

void loop() {
    uint8_t currentCount;
    
    ATOMIC(
        currentCount = stepCount;  // Atomic read
    )
    
    if (currentCount >= 16) {
        ATOMIC(
            stepCount = 0;  // Atomic write
        )
        doSomething();
    }
}
```

#### Keep It Short

Keep atomic sections as short as possible to minimize interrupt latency. Only include the actual shared variable access inside the `ATOMIC()` block:
```cpp
// Good - minimal atomic section
ATOMIC(mute = new_mute)
updateDisplay(new_mute);  // Outside atomic section

// Less ideal - unnecessary code in atomic section
ATOMIC(
    mute = new_mute;
    updateDisplay(new_mute);  // This doesn't need to be atomic!
)
```

## License

MIT License - Copyright (c) 2025 Romulo Silva

## Support & Community

- **Documentation**: [GitHub Repository](https://github.com/midilab/uClock)
- **Issues**: Report bugs via GitHub Issues
- **Contact**: contact@midilab.co

---

**uClock** - Precision timing for creative minds.
