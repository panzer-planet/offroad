#!/usr/bin/env python3
"""Frame-spike and load-time benchmark: one scripted run of the game, summarised.

    tools/spike_bench.py <binary> <scenario> <preset 0-3> [log]

Scenarios (cape unless noted):
  n2    spawn on the N2 across the Cape Flats, full throttle for 60 s
  chap  Chapman's Peak, half throttle for 45 s (runs off at the first bend; the streaming still counts)
  tele  the N2 drive, teleported to the city at 25 s and to Chapman's Peak at 40 s
  load  the N2 spawn standing still for 14 s (load time)
  sani  Sani's spawn, standing still for 14 s
  pilot   swartberg: the road autopilot down the R407 south of Prince Albert (100 km/h, braking for bends), 120 s
  manual  swartberg: the same R407 start at half throttle, no autopilot (general driving's cost), 60 s
  cpilot  cape: the road autopilot from Spine Road over its bridge (town, junctions), at 70 s re-routed 45 km
          to Chapman's Peak (the long plan's hitch), 90 s

The window opens unfocused at 1920x1080 (OFFROAD_WINDOW) so it never takes the keyboard. Only the
process started here is killed. Prints: when the first live frame landed (process start, glfwInit, to
the end of the loading screen), fps and GPU averages, spikes after it (OFFROAD_STATS's SPIKE lines:
frames over 1.5x the frame period) split into driving and the 3 s after a teleport, and which phase
was the biggest in each. Spikes with 'input' over 50 ms are skipped: an unfocused window's event pump
stalls when another app is activated, not the game.
"""
import collections
import os
import re
import subprocess
import sys
import time

SCENARIOS = {
    'n2': (62, ['--map', 'cape', '--spawn', '-5583', '3964'], '0:-5583,3964,65', '1 0', []),
    'chap': (47, ['--map', 'cape', '--spawn', '25977', '-45'], '0:25977,-45,123', '0.5 0', []),
    'tele': (57, ['--map', 'cape', '--spawn', '-5583', '3964'], '0:-5583,3964,65 25:22100,14700,0 40:25977,-45,123', '1 0', [25, 40]),
    'load': (14, ['--map', 'cape', '--spawn', '-5583', '3964'], '0:-5583,3964,65', '', []),
    'sani': (14, ['--map', 'sani'], '', '', []),
    'pilot': (120, ['--map', 'swartberg', '--spawn', '-10350', '7406'], '0:-10350,7406,190 8:d-11300,5250', '', []),
    'manual': (60, ['--map', 'swartberg', '--spawn', '-10350', '7406'], '0:-10350,7406,190', '0.5 0', []),
    'cpilot': (90, ['--map', 'cape', '--spawn', '-3502', '4416'], '0:-3502,4416,-21 8:d-4219,6283 70:d25977,-45', '', []),
}


def main():
    binary, scenario, preset = sys.argv[1], sys.argv[2], sys.argv[3]
    log = sys.argv[4] if len(sys.argv) > 4 else f'spike_{scenario}_{preset}.log'
    secs, args, events, drive, teleports = SCENARIOS[scenario]
    env = dict(os.environ, OFFROAD_EVENTS=events, OFFROAD_DRIVE=drive, OFFROAD_STATS='1', OFFROAD_PRESET=preset,
               OFFROAD_WINDOW='64 25 1920 1080')
    with open(log, 'w') as out:
        game = subprocess.Popen([os.path.abspath(binary)] + args, env=env, stdout=out, stderr=subprocess.STDOUT,
                                cwd=os.path.dirname(os.path.abspath(binary)))
        time.sleep(secs)
        game.terminate()
        try:
            game.wait(2)
        except subprocess.TimeoutExpired:
            game.kill()
    lines = open(log).read().splitlines()
    loaded = next((float(m.group(1)) for m in (re.search(r'first live frame at ([\d.]+)', l) for l in lines) if m), None)
    stats = [re.match(r'\s*(\d+) fps\s+frame\s+[\d.]+ ms\s+gpu\s+([\d.]+)', l) for l in lines]
    stats = [m for m in stats if m][5:]
    driving, teleport, phases = [], [], collections.Counter()
    for l in lines:
        if not l.startswith('SPIKE'):
            continue
        t = float(re.search(r't=([\d.]+)', l).group(1))
        if loaded is not None and t <= loaded or float(re.search(r'input ([\d.]+)', l).group(1)) > 50:
            continue
        parts = {k: float(v) for k, v in re.findall(r'(physics|grass|terrain|scenery|truck|ui|bgfx|input) ([\d.]+)', l)}
        phases[max(parts, key=parts.get)] += 1
        frame = float(re.search(r'frame ([\d.]+)', l).group(1))
        (teleport if any(0 <= t - x < 3 for x in teleports) else driving).append(frame)
    worst = lambda s: f'{len(s)}, worst {max(s) if s else 0:.0f} ms'
    fps = sum(int(m.group(1)) for m in stats) / max(len(stats), 1)
    gpu = sum(float(m.group(2)) for m in stats) / max(len(stats), 1)
    print(f'{scenario} preset {preset}: first live frame at {loaded} s  fps {fps:.1f}  gpu {gpu:.1f} ms  '
          f'spikes driving {worst(driving)}  after teleports {worst(teleport)}  by phase {dict(phases)}')


if __name__ == '__main__':
    main()
