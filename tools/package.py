#!/usr/bin/env python3
"""Build a copy of the game to share: dist/offroad-<platform>-<commit>.zip, unzipped and run anywhere.

    python3 -I tools/package.py [--no-cape-buildings] [--skip-build] [--name NAME]

<platform> is windows, macos or linux. --name NAME puts NAME in place of the commit (the release workflow,
.github/workflows/release.yml, passes the tag: dist/offroad-windows-v0.1.0.zip); README.txt names the commit
either way.

Builds a Release in build-package/ with the C++ runtime linked in (OFFROAD_STATIC_RUNTIME: no Visual C++
Redistributable needed; macOS has its own), then zips the executable with assets/, vehicles/, CREDITS.md and a
README.txt. The game finds its files beside the executable when there's an assets folder there (src/paths.h), and
keeps its settings in params/ beside it. On Windows it finds Visual Studio's compiler itself if it isn't on PATH.

Only what git tracks goes in, plus the Cape's 1.2 M generated buildings unless --no-cape-buildings (~100 MB of
JSON). Not the buildings caches (*.bin, tied to the JSON's mtime, which a zip doesn't keep: the first load remakes
them).
"""
import glob
import os
import shutil
import subprocess
import sys
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, 'build-package')
DIST = os.path.join(ROOT, 'dist')

README = """Offroad
=======

A 4x4 simulator on real South African terrain: the Cape Peninsula, Prince Albert and the Swartberg Pass, Sani Pass.

{run}
Pick a map and a vehicle on the title screen. If it runs slowly, Esc opens the menu: try the Medium or Low preset.

Keys (a gamepad works too; Esc lists everything):
  W / S, A / D   throttle / brake (reverse when stopped), steer      Space  handbrake
  L  low range   C  centre diff lock / 2H-4H   X / Z  rear / front locker   M  manual box, Q / E shift
  H  headlights  Tab  map (right-click a road to plan a route, P drives it)   R  restart, Shift-R  right the truck
  F11  full screen   Esc  pause and settings

Settings are kept in {settings} beside the program; delete the folder to remove the game.
Built from {version}. Models, textures, music and map data are credited in CREDITS.md.
"""

RUN = {
    'windows': 'Run offroad.exe. Windows may say "Windows protected your PC" (the program isn\'t signed): More info, then '
               'Run anyway.',
    'macos': 'Run offroad (double-click it, or ./offroad in Terminal). The program isn\'t signed, so macOS blocks it the\n'
             'first time: right-click it, Open, then Open again (macOS 15 and later: System Settings, Privacy & Security,\n'
             'Open Anyway); or in Terminal, before running it: xattr -dr com.apple.quarantine <this folder>',
}


def vcvars():
    """vcvars64.bat of the newest Visual Studio with C++ (None if cl is on PATH already)."""
    if shutil.which('cl'):
        return None
    roots = [os.environ.get('ProgramFiles', r'C:\Program Files'), os.environ.get('ProgramFiles(x86)', r'C:\Program Files (x86)')]
    found = []
    for root in roots:
        found += glob.glob(os.path.join(root, 'Microsoft Visual Studio', '*', '*', 'VC', 'Auxiliary', 'Build', 'vcvars64.bat'))
    if not found:
        sys.exit('package: no Visual Studio with the C++ workload found (vcvars64.bat)')
    return sorted(found)[-1]


def run(command):
    """Runs a shell command, inside Visual Studio's environment on Windows."""
    if os.name == 'nt':
        # Through a batch file: cmd /c mangles a quoted path given on its command line.
        bat = vcvars()
        script = os.path.join(BUILD + '.bat')
        with open(script, 'w') as f:
            f.write('@echo off\n' + ('call "%s" >nul || exit /b 1\n' % bat if bat else '') + command + '\n')
        result = subprocess.run(['cmd', '/c', script], cwd=ROOT)
        os.remove(script)
    else:
        result = subprocess.run(command, shell=True, cwd=ROOT)
    if result.returncode:
        sys.exit('package: failed: ' + command)


def main():
    args = sys.argv[1:]
    label = None
    if '--name' in args:
        i = args.index('--name')
        label = args[i + 1] if i + 1 < len(args) else ''
        if not label or label.startswith('-') or any(c in label for c in '/\\:'):
            sys.exit(__doc__)
        del args[i:i + 2]
    unknown = [a for a in args if a not in ('--no-cape-buildings', '--skip-build')]
    if unknown:
        sys.exit(__doc__)
    if '--skip-build' not in args:
        generator = '-G Ninja ' if shutil.which('ninja') or os.name == 'nt' else ''
        run('cmake -S . -B build-package %s-DCMAKE_BUILD_TYPE=Release -DOFFROAD_STATIC_RUNTIME=ON' % generator)
        run('cmake --build build-package --target offroad --parallel %d' % (os.cpu_count() or 4)) # make: not one job
    exe = 'offroad.exe' if os.name == 'nt' else 'offroad'
    built = os.path.join(BUILD, exe)
    if not os.path.exists(built):
        sys.exit('package: no ' + built)

    commit = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=ROOT, capture_output=True, text=True).stdout.strip() or 'unknown'
    platform = 'windows' if os.name == 'nt' else 'macos' if sys.platform == 'darwin' else sys.platform
    name = 'offroad-%s-%s' % (platform, label or commit)
    os.makedirs(DIST, exist_ok=True)
    archive = os.path.join(DIST, name + '.zip')

    # What git tracks, so nothing else lying in the tree (the vehicles' source downloads, caches) goes out; plus the
    # Cape's buildings, generated locally.
    # -z: names as they are, a space or an accent in one not splitting or quoting it out of the zip.
    tracked = set(subprocess.run(['git', 'ls-files', '-z', 'assets', 'vehicles'], cwd=ROOT, capture_output=True, text=True,
                                 encoding='utf-8').stdout.split('\0')) - {''}
    if '--no-cape-buildings' not in args and os.path.exists(os.path.join(ROOT, 'assets', 'maps', 'cape', 'buildings.json')):
        tracked.add('assets/maps/cape/buildings.json')

    def skip(rel):
        return rel.replace('\\', '/') not in tracked

    files = [(built, exe), (os.path.join(ROOT, 'CREDITS.md'), 'CREDITS.md')]
    for folder in ('assets', 'vehicles'):
        for dirpath, _, names in os.walk(os.path.join(ROOT, folder)):
            for n in names:
                path = os.path.join(dirpath, n)
                rel = os.path.relpath(path, ROOT)
                if not skip(rel):
                    files.append((path, rel))
    total = 0
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        readme = README.format(run=RUN.get(platform, 'Run ./offroad.'),
                               settings='params\\settings.json' if os.name == 'nt' else 'params/settings.json',
                               version='%s (commit %s)' % (label, commit) if label else 'commit ' + commit)
        z.writestr(name + '/README.txt', readme.replace('\n', '\r\n' if os.name == 'nt' else '\n'))
        # On macOS and Linux z.write keeps the file's Unix mode (ZipInfo.from_file), so the game stays executable.
        for path, rel in files:
            z.write(path, name + '/' + rel.replace('\\', '/'))
            total += os.path.getsize(path)
    print('%s: %d files, %.0f MB unpacked, %.0f MB zipped' % (archive, len(files) + 1, total / 1e6, os.path.getsize(archive) / 1e6))


if __name__ == '__main__':
    main()
