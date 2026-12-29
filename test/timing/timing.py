"""Simulate uClock following external clocks and print the timing tables of the README."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

BPM = (90, 120, 174)
TIMERS = (0, 1)
NON_STRICT, STRICT, STRICT_BUFFER = (0, 0), (1, 0), (1, 24)
MODES = {NON_STRICT: "Non-strict", STRICT: "Strict", STRICT_BUFFER: "Strict, buffer of 24"}
PHASES = ((1, 50), (1, 2100), (1, 4500))
SEEDS = tuple((seed, seed * 700 % 5000 + 50) for seed in range(1, 17))
# columns printed by timing.cpp
STEP, GAP, LATE_BEAT, ALONE, PULSES_LATE, LOW_TEMPO, HIGH_TEMPO = range(7)

runs = {}


def add(name, scenario, mode, ppqn, jitter=0, set_tempo=1, first=40, last=95, bpms=BPM):
    strict, buffer = mode
    runs[name, mode, ppqn, jitter] = [
        (scenario, strict, ppqn, buffer, bpm, jitter, timer, seed, phase, set_tempo, first, last)
        for bpm in bpms for timer in TIMERS for seed, phase in (SEEDS if jitter else PHASES)
    ]


def build(directory):
    root = Path(__file__).resolve().parents[2]
    here = Path(__file__).resolve().parent
    compiler = shutil.which("g++") or shutil.which("clang++")
    if compiler is None:
        raise SystemExit("A native C++ compiler (g++ or clang++) is required")
    source = directory / "src"
    shutil.copytree(root / "src", source)
    shutil.copy(here / "timer.h", source / "platforms" / "software.h")
    executable = directory / "timing"
    subprocess.run([
        compiler, "-std=gnu++17", "-O2", "-w", "-DUSE_UCLOCK_SOFTWARE_TIMER",
        "-I", str(here), "-I", str(source), str(here / "timing.cpp"),
        str(source / "uClock.cpp"), "-o", str(executable),
    ], check=True)
    return executable


def table(title, head, rows):
    print(f"\n{title}\n")
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for row in rows:
        print("| " + " | ".join(row) + " |")


def main():
    for mode in MODES:
        for ppqn in (24, 4, 1):
            for name in ("steady", "ramp", "jump", "lost", "stop"):
                add(name, name, mode, ppqn)
            add("lock", "steady", mode, ppqn, set_tempo=0, first=0, last=96)
            add("lock_tempo_set", "steady", mode, ppqn, first=0, last=96)
            add("lock_jump", "jump", mode, ppqn, last=199)
        for jitter in (1000, 3000, 6000):
            add("steady", "steady", mode, 24, jitter)
        for name in ("late", "late_at"):
            add(name, name, mode, 24, 4000, bpms=(120,))

    with tempfile.TemporaryDirectory(prefix="uclock-timing-") as temporary:
        executable = build(Path(temporary))

        def run(arguments):
            result = subprocess.run([str(executable), *map(str, arguments)],
                                    check=True, capture_output=True, text=True, timeout=20)
            return [float(value) for value in result.stdout.split()]

        jobs = [(name, arguments) for name, group in runs.items() for arguments in group]
        with ThreadPoolExecutor(max(1, (os.cpu_count() or 2) // 2)) as pool:
            results = {name: [] for name in runs}
            for (name, _), values in zip(jobs, pool.map(lambda job: run(job[1]), jobs)):
                results[name].append(values)

    def worst(column, name, mode, ppqn=24, jitter=0):
        return max(abs(values[column]) for values in results[name, mode, ppqn, jitter])

    def beats(name, mode, ppqn, since=0):
        late = max(values[LATE_BEAT] for values in results[name, mode, ppqn, 0])
        return "right away" if late < since else f"{late - since:.1f}"

    modes = list(MODES.values())
    print(f"{len(jobs)} runs. Each number is the worst of them")

    clocks = [("steady", ppqn, 0) for ppqn in (24, 4, 1)]
    clocks += [(name, ppqn, 0) for name in ("ramp", "jump") for ppqn in (24, 4, 1)]
    clocks += [("steady", 24, jitter) for jitter in (1000, 3000, 6000)]
    names = {"steady": "Steady", "ramp": "Tempo going up 50% along 32 beats", "jump": "Sudden tempo jump of 50%"}
    label = lambda name, jitter: f"{jitter // 1000} ms of jitter" if jitter else names[name]

    table("Distance of the steps from their right place, in ms", ["External clock", "Input"] + modes, [
        [label(name, jitter), f"{ppqn} PPQN"] + [f"{worst(STEP, name, mode, ppqn, jitter):.2f}" for mode in MODES]
        for name, ppqn, jitter in clocks])
    table("Uneven distance between ticks, in ms, 24 PPQN input", ["External clock"] + modes, [
        [label("steady", jitter)] + [f"{worst(GAP, 'steady', mode, 24, jitter):.2f}" for mode in MODES]
        for jitter in (0, 1000, 3000, 6000)])
    table("Beats to have the steps less than 5 ms from their right place",
          ["Input", "Non-strict", "Non-strict, tempo set before", "Strict", "Strict, tempo set before",
           "Non-strict, after the jump", "Strict, after the jump"], [
        [f"{ppqn} PPQN"] + [beats(name, mode, ppqn) for mode in (NON_STRICT, STRICT) for name in ("lock", "lock_tempo_set")]
        + [beats("lock_jump", mode, ppqn, 48) for mode in (NON_STRICT, STRICT)]
        for ppqn in (24, 4, 1)])
    table("Clock stopped for 3 seconds, and pulses lost", ["Input"] + [
        f"{mode}, {what}" for mode in ("Non-strict", "Strict") for what in ("steps played alone", "pulses late for each one lost")], [
        [f"{ppqn} PPQN"] + [text for mode in (NON_STRICT, STRICT) for text in (
            "{:.0f} to {:.0f}".format(min(v[ALONE] for v in results["stop", mode, ppqn, 0]), worst(ALONE, "stop", mode, ppqn)),
            f"{worst(PULSES_LATE, 'lost', mode, ppqn):.2f}")]
        for ppqn in (24, 4, 1)])
    table("Pulses processed from 0 to 4 ms late, 24 PPQN at 120 bpm",
          ["", "Worst step, non-strict", "Worst step, strict", "getTempo()"], [
        [call] + [f"{worst(STEP, name, mode, 24, 4000):.2f}" for mode in (NON_STRICT, STRICT)]
        + ["{:.1f} to {:.1f}".format(min(v[LOW_TEMPO] for v in results[name, NON_STRICT, 24, 4000]),
                                     max(v[HIGH_TEMPO] for v in results[name, NON_STRICT, 24, 4000]))]
        for call, name in (("clockMe()", "late"), ("clockMeAt()", "late_at"))])


if __name__ == "__main__":
    main()
