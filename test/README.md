# uClock tests

All the commands here run from the root of the library.

## What is tested, and where

The logic of uClock is the same on all boards, and the native tests run it on your computer. What changes from board to board is the timer and the interrupts: these are tested with the real compiled firmware on an emulator, where there is one that works for it.

| Board | Emulator | Firmware |
|-------|----------|----------|
| AVR: Nano, Uno (ATmega328P) | [simavr](https://github.com/buserror/simavr) 1.7, with a patch | [`nano/firmware`](nano/firmware/firmware.ino) |
| STM32: Blue Pill (STM32F103) | [Renode](https://renode.io) 1.17.1 | [`stm32/firmware`](stm32/firmware/firmware.ino) |
| ESP32 | [QEMU, Espressif version](https://github.com/espressif/qemu) 9.2.2 | [`esp32/firmware`](esp32/firmware/firmware.ino) |
| RP2040 | none. `test_rp2040_timer.py` runs the real timer code against a fake SDK | - |
| AVR: Mega, Leonardo | none, but the timer code is the same as the Nano | - |
| ESP32-S3, ESP32-C3 | none, but the timer code is the same as the ESP32 | - |
| Teensy 4.1, Seeed XIAO M0 | none, only compiled | - |

An emulator is not a real board. Before a release, listen to it on the ones you have, starting with the ones without emulator.

| Test | Needs | Time | When |
|------|-------|------|------|
| [Native tests](#native-tests) | PlatformIO | 15 seconds | on every change |
| [RP2040 timer](#rp2040-timer) | Python 3, g++ | 2 seconds | changes on `rp2040.h` |
| [Timing simulation](#timing-simulation) | Python 3, g++ | 10 seconds | changes on the external sync |
| [Nano on simavr](#nano-on-simavr) | arduino-cli, simavr | 1 minute | changes on `avr.h`, or that add work to each tick |
| [STM32 on Renode](#stm32-on-renode) | arduino-cli, Renode | 1 minute | changes on `stm32.h` |
| [ESP32 on QEMU](#esp32-on-qemu) | arduino-cli, QEMU | 30 seconds | changes on `esp32.h`, or on the locks |
| [All the boards](#all-the-boards) | arduino-cli | some minutes | changes on `src/platforms`, and before a release |

The times don't count the setup. The emulators were tested on Linux.

## Native tests

The real uClock code running on your computer, with a time controlled by the tests: internal clock, external sync, strict mode, shuffle, sync outputs, changes while playing, software timer and trace.

If you don't have [PlatformIO](https://docs.platformio.org/en/latest/core/installation/index.html), install it only for this folder:

```sh
python3 -m venv .venv
.venv/bin/pip install platformio
```

And run:

```sh
.venv/bin/pio test -e native
```

With PlatformIO already installed it is just `pio test -e native`. It needs `gcc` and `g++`. The first run downloads the [Unity](https://github.com/ThrowTheSwitch/Unity) test framework.

Expected result:

```text
================= 72 test cases: 72 succeeded =================
```

The note about the software timer is normal, the tests use it. To add a test, write a function on `native/test_uclock.cpp` and add it to the `RUN_TEST()` list at the end of the file.

## RP2040 timer

```sh
python3 test/test_rp2040_timer.py
```

Expected result: it ends with no error. If something is wrong it tells what.

## Timing simulation

Makes the timing tables of the main README. It runs uClock 2352 times following external clocks of 90, 120 and 174 bpm: steady, changing tempo, with jitter, losing pulses, stopping. Both kinds of hardware timers are simulated: the ones that use a new interval right away (AVR, ESP32) and the ones that use it from the next tick (Teensy, STM32, RP2040, XIAO).

```sh
python3 test/timing/timing.py
```

Expected results, always the same numbers for the same code. Distance of the steps from their right place, worst of all runs in milliseconds:

| External clock | Input | Non-strict | Strict |
|----------------|-------|------------|--------|
| Steady | 24 PPQN | 0.05 | 0.00 |
| | 4 PPQN | 0.26 | 0.00 |
| | 1 PPQN | 1.41 | 0.07 |
| Tempo going up 50% along 32 beats | 24 PPQN | 0.32 | 0.00 |
| | 4 PPQN | 8.01 | 0.00 |
| | 1 PPQN | 88.36 | 7.66 |
| Sudden tempo jump of 50% | 24 PPQN | 8.57 | 0.00 |
| | 4 PPQN | 55.35 | 28.44 |
| | 1 PPQN | 221.34 | 139.02 |
| 1 ms of jitter | 24 PPQN | 1.86 | 1.00 |
| 3 ms of jitter | 24 PPQN | 5.50 | 3.00 |
| 6 ms of jitter | 24 PPQN | 17.90 | 6.74 |

Beats to have the steps less than 5 ms from their right place:

| Input | Non-strict | Non-strict, tempo set before | Strict | Strict, tempo set before |
|-------|------------|------------------------------|--------|--------------------------|
| 24 PPQN | 0.2 | 0.2 | right away | right away |
| 4 PPQN | 8.0 | 2.5 | 0.2 | right away |
| 1 PPQN | 52.2 | 5.0 | 1.8 | right away |

If your change makes them better or worse on purpose, update these tables and the ones on the main README.

## Emulators

They run what [arduino-cli](https://arduino.github.io/arduino-cli/latest/installation/) compiles. Install the core of the board you want to test too, see [All the boards](#all-the-boards) for the address of the STM32 one:

```sh
arduino-cli core install arduino:avr
arduino-cli core install STMicroelectronics:stm32
arduino-cli core install esp32:esp32
```

### Installing the emulators, per system

The Setup sections below download the emulators themselves, and those commands work on any Linux. What changes per system is arduino-cli, the packages the builds need, and where to get Renode and the QEMU of the ESP32 test.

#### Arch Linux

```sh
sudo pacman -S --needed base-devel libelf python platformio-core arduino-cli
```

- arduino-cli, PlatformIO (`platformio-core`), Python and libelf are in the official repositories. `base-devel` brings the compiler and `make`.
- Renode: the [`renode-bin`](https://aur.archlinux.org/packages/renode-bin) package of the AUR has the 1.17.1 of the tests: `yay -S renode-bin`. The tarball of the Setup section below works the same, and so does the `renode-1.17.1-1-x86_64.pkg.tar.xz` of the [release page](https://github.com/renode/renode/releases/tag/v1.17.1), with `pacman -U`.
- The ESP32 test needs the Espressif QEMU of its Setup section: the `qemu` of the system does not emulate the ESP32.
- simavr is built from source with the patch of the [nano test](#nano-on-simavr); the `simavr` packages of the AUR don't have it.

#### macOS

- arduino-cli: `brew install arduino-cli`. For PlatformIO, the [venv of the native tests](#native-tests) is enough.
- Renode: `brew install renode/tap/renode`, the tap of the Renode makers. Or the [`renode-1.17.1.osx-arm64-portable.dmg`](https://github.com/renode/renode/releases/tag/v1.17.1) of the release page, on Apple Silicon: their README tells the `alias renode=...` that the command line needs.
- QEMU: the apple-darwin tarball of the Setup section below, `-aarch64-` on Apple Silicon and `-x86_64-` on Intel. They need macOS 15 or newer.
- simavr builds as on Linux: the compiler and `make` come with the Command Line Tools (`xcode-select --install`), and `brew install libelf` the library it links to.
- macOS has no `timeout` for the ESP32 test: `brew install coreutils` and use `gtimeout`, or close the emulator yourself.

#### Windows

- The commands of this page are written around the Linux tools (`timeout`, `/tmp`, the tarballs), and the emulators were tested on Linux. The easy way is the [Windows Subsystem for Linux](https://learn.microsoft.com/en-us/windows/wsl/install): after `wsl --install` every command here works inside it, with `sudo apt install build-essential libelf-dev python3` for the packages.
- Native installers exist too: the [MSI of arduino-cli](https://arduino.github.io/arduino-cli/latest/installation/), the [`renode-1.17.1.setup.exe`](https://github.com/renode/renode/releases/tag/v1.17.1) of the Renode release page, and the mingw QEMU of the Espressif one. simavr has no Windows build, its test runs inside WSL.

### Nano on simavr

The compiled firmware running on simavr, an ATmega328P emulator, with a MIDI clock of 24 PPQN on pin D2. It measures the CPU time used by uClock, and how long a step takes to be out after its pulse.

#### Setup

You need `gcc`, `make`, `git` and libelf (`libelf-dev` on Debian and Ubuntu, `libelf` on Arch).

simavr is built from its source, with a patch. The real chip keeps the count of a timer that is stopped, and simavr 1.7 doesn't. uClock stops the timer for a moment on every tempo change, so without the patch the steps look 3.5 ms off when they are not. simavr is GPL v3, and so is `nano/simavr.patch`. It is only for this test, nothing of it goes into your sketch.

```sh
# simavr needs avr-gcc, use the one that comes with the Arduino core
export PATH="$(ls -d ~/.arduino15/packages/arduino/tools/avr-gcc/*/bin | tail -1):$PATH"

git clone --depth 1 --branch v1.7 https://github.com/buserror/simavr /tmp/simavr
patch -p1 -d /tmp/simavr < test/nano/simavr.patch
make -C /tmp/simavr/simavr RELEASE=1
gcc -O2 -I/tmp/simavr/simavr/sim -I/tmp/simavr/simavr test/nano/emulator.c \
    /tmp/simavr/simavr/obj-*/libsimavr.a -lelf -lm -o /tmp/emulator
```

#### Run

```sh
arduino-cli compile --fqbn arduino:avr:nano --library . \
    --build-path /tmp/nano test/nano/firmware
arduino-cli compile --fqbn arduino:avr:nano --library . \
    --build-property "compiler.cpp.extra_flags=-DSTRICT" \
    --build-path /tmp/nano_strict test/nano/firmware

# firmware, clock, bpm, seconds
/tmp/emulator /tmp/nano/firmware.ino.elf external 120 20
/tmp/emulator /tmp/nano_strict/firmware.ino.elf external 120 20
/tmp/emulator /tmp/nano/firmware.ino.elf internal 126 20
```

Expected results, with version 1.8.8 of the Arduino AVR core:

| | Non-strict, 120 bpm | Strict, 120 bpm | Internal clock, 126 bpm |
|---|---------------------|-----------------|-------------------------|
| CPU time in interrupts | 2.6% | 3.2% | 1.3% |
| Longest interrupt | 0.30 ms | 0.34 ms | 0.04 ms |
| Steps | 144 of 144 | 144 of 144 | - |
| Worst step | 0.31 ms from its pulse | 0.35 ms from its pulse | - |
| Tempo | - | - | 126.01 bpm |
| Worst tick | - | - | 0.007 ms from its place |

A different number of steps is an error: some were lost or played twice.

### STM32 on Renode

A Blue Pill with the tempo changing all the time, and then following a clock of 24 PPQN at 120 bpm on both modes. It checks the number of ticks and the time between them. `stm32f103.repl` adds to the STM32F103 of Renode what is missing to run an Arduino firmware: the real speed of the timers and a working clock control.

#### Setup

```sh
curl -L https://github.com/renode/renode/releases/download/v1.17.1/renode-1.17.1.linux-portable.tar.gz | tar xz -C /tmp
```

#### Run

```sh
arduino-cli compile --fqbn STMicroelectronics:stm32:GenF1:pnum=BLUEPILL_F103C8 --library . \
    --build-path /tmp/stm32 test/stm32/firmware
rm -f /tmp/stm32.txt
/tmp/renode_1.17.1-portable/renode --disable-xwt --console --plain \
    -e "\$elf=@/tmp/stm32/firmware.ino.elf; \$output=@/tmp/stm32.txt; include @$PWD/test/stm32/stm32.resc"
cat /tmp/stm32.txt
```

It takes almost one minute, and prints many warnings about parts of the chip that uClock doesn't use. The result is in the file. Expected, with version 3.1.0 of the STM32 core:

```text
tempo changes: ticks 360 of 361, too early 0, too late 0
external clock, non-strict: ticks 288 of 288, too early 0, too late 0
external clock, strict: ticks 288 of 288, too early 0, too late 0
done
```

One tick of difference on the tempo changes is fine, any tick too early or too late is not.

### ESP32 on QEMU

Internal clock, 200 tempo changes and a clock of 24 PPQN at 125 bpm on both modes, with uClock running on its FreeRTOS task. It is the test for crashes, locks and a timer that stops. Some functions are called before `init()` on purpose.

#### Setup

```sh
curl -L https://github.com/espressif/qemu/releases/download/esp-develop-9.2.2-20261109/qemu-xtensa-softmmu-esp_develop_9.2.2_20261109-x86_64-linux-gnu.tar.xz | tar xJ -C /tmp
```

The same release page has it for macOS (`-aarch64-apple-darwin` on Apple Silicon, `-x86_64-apple-darwin` on Intel, macOS 15 or newer) and for Windows (`-x86_64-w64-mingw32`).

#### Run

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --library . \
    --build-path /tmp/esp32 test/esp32/firmware
timeout 25 /tmp/qemu/bin/qemu-system-xtensa -nographic -machine esp32 -no-reboot \
    -drive file=/tmp/esp32/firmware.ino.merged.bin,if=mtd,format=raw < /dev/null
```

The firmware doesn't end by itself, `timeout` closes the emulator. Expected, with versions 3.3.12 and 4.0.0 of the ESP32 core:

```text
internal clock at 120 bpm: 119.4 bpm
200 tempo changes: clock stopped on 0
external clock, non-strict: ticks 480 of 480, steps 20, out of order 0
external clock, strict: ticks 480 of 480, steps 20, out of order 0
done
```

This emulator runs on the time of your computer, not on an exact one. The tempo changes a bit on each run, and one or two ticks more or less are normal. What can't happen is a clock stopped, a step out of order, or a restart before `done`. Don't use it to measure timing.

## All the boards

`all_features` uses everything uClock has, only to check that it compiles. Install the cores and compile it for each board. Skip `config init` if you already use arduino-cli:

```sh
arduino-cli config init
arduino-cli config add board_manager.additional_urls \
    https://www.pjrc.com/teensy/package_teensy_index.json \
    https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json \
    https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json \
    https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
arduino-cli core update-index
arduino-cli core install arduino:avr teensy:avr esp32:esp32 STMicroelectronics:stm32 rp2040:rp2040 Seeeduino:samd

for board in arduino:avr:nano arduino:avr:mega teensy:avr:teensy41 \
    esp32:esp32:esp32s3 esp32:esp32:esp32c3 \
    STMicroelectronics:stm32:GenF4:pnum=BLACKPILL_F411CE \
    rp2040:rp2040:rpipico Seeeduino:samd:seeed_XIAO_m0; do
  arduino-cli compile --fqbn $board --library . test/all_features > /dev/null 2>&1 \
    && echo "$board OK" || echo "$board FAILED"
done
```

Expected result: `OK` on all of them. The cores take some gigabytes of disk, install only the ones you need.

The examples need these boards and libraries:

```sh
arduino-cli lib install "MIDI Library" "USB-MIDI" "U8g2" "Adafruit NeoPixel" "Adafruit TinyUSB Library"
arduino-cli compile --fqbn arduino:avr:uno --library . examples/MidiClock
```

| Example | Board (`--fqbn`) |
|---------|------------------|
| MidiClock, GenericMasterOrExternalSync, AcidStepSequencer, AVRUartSlaveMidiClockMonitor | `arduino:avr:uno` |
| LeonardoUsbSlaveMidiClockMonitor | `arduino:avr:leonardo` |
| TeensyUsbMasterMidiClock, TeensyUsbSlaveMidiClock, TeensyUsbSlaveMidiClockMonitor | `teensy:avr:teensy41:usb=serialmidi` |
| ESP32UartMasterMidiClock | `esp32:esp32:esp32s3` |
| STM32UartMasterMidiClock | `STMicroelectronics:stm32:GenF4:pnum=BLACKPILL_F411CE` |
| RP2040UsbUartMasterClock | `rp2040:rp2040:rpipico:usbstack=tinyusb` |
| XiaoUsbMasterMidiClock | `Seeeduino:samd:seeed_XIAO_m0:usbstack=tinyusb` |

Last checked with Arduino AVR 1.8.8, Teensy 1.62.0, ESP32 3.3.12, STM32 3.1.0, RP2040 6.5.0 and Seeeduino SAMD 1.8.6. All the examples and `all_features` compiled.

### Memory used on the Nano

The `Memory Usage` table of the main README comes from the sizes that `arduino-cli compile --fqbn arduino:avr:nano` prints: a sketch that uses only that feature, minus the same sketch without it. The first line is minus an empty sketch, 444 bytes of flash and 9 of RAM.
