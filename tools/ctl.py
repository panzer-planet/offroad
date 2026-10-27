#!/usr/bin/env python3
"""Drive a running game over its control port (src/control.h): for scripted checks and live looking around.

    python3 -I tools/ctl.py launch --map swartberg [--vehicle corolla] [--spawn X Z] [--env K=V ...]
    python3 -I tools/ctl.py "orbit 0 0.2 12" "shot front" "look animal 0 6 90 0.8 35" "wait 2" "shot hare"
    python3 -I tools/ctl.py state
    python3 -I tools/ctl.py quit        (or: kill, if it won't answer)

launch starts build/offroad with OFFROAD_CONTROL set (its log in .cache/ctl/offroad.log), waits until the map has
loaded, and prints the state. Every other argument is a command, sent in turn, each printing the game's answer.
The game's commands:

    state                                  JSON: map, loading, paused, fps, bgfx vertex buffers in use, the truck, the person on foot (walker), the camera, the nearest
                                           animals (to the person on foot, else the truck), and wheels (FL FR RL RR):
                                           offset of each centre from its mount in the body's drawn frame (m: x left, y travel,
                                           z forward), peakLateral, the largest |x| since the previous state, rut (m already pressed
                                           under the tyre) and newSinkage (m this step added to it)
    orbit YAW PITCH DISTANCE [SPIN]        the chase camera's orbit (rad, rad, m, rad/s turning it round)
    look X H Z  TX TH TZ [FOV]             a fixed camera at (X, Z), H m over the ground, looking at (TX, TZ), TH m up
    look animal [N] [DIST] [SIDE] [H] [FOV]  beside the Nth nearest animal (as state's), following it: DIST m off,
                                           SIDE degrees round from its heading (90 its left flank), H m over it
    follow                                 back to the chase camera
    drive THROTTLE [STEER]                 holds the pedals (-1..1; negative brakes, then reverses) until changed or
                                           another map loads; on foot, walking forward and right instead
    stance walk|run|crouch                 on foot: how it walks
    face YAW [PITCH]                       on foot: where it looks (rad; yaw from +z towards +x)
    key NAME...                            taps keys for a frame: l c x z r m q e b t p h i n tab space [ ], f (out / in),
                                           f1 (the panels), f3 (the physics view)
    event SPEC                             an OFFROAD_EVENTS event without its time: r, 100,200, vcorolla, o13, p2, ...
    animals at X Z | animals tame 0|1      a group of each species there; nothing scares them
    set NAME VALUE                         a setting by its settings.json name for this run, not saved (the sound, its
                                           volumes and the minimap too; also preset 0-3, cascades N)
    story [n1]                             start Story mode (as the main menu's), reloading into its first stage (n1:
                                           straight to the N1 cinematic)
    puncture WHEEL [sidewall]              a tyre (0-3: FL FR RL RR) punctured, or its sidewall cut
    ground X Z                             JSON: the ground's height there as carved, the DEM's, the top (a deck), the road
    titlesun HOUR | titleshot SPEC         the title screen's sun and shot
    use | skip                             Story's E (look and buy) and Space (past a card)
    raise [0|1] | shoot | zoom Z           the photo camera on foot: up or down, take a picture, zoom 0..1
    photo                                  the last picture's score (src/photo.h): price, facts, the editor's note
    hud 0|1                                hide or show the dashboard, map, panels and stats (clean shots), map to map
    pause [0|1]                            toggle or set the pause
    quit

and this script's own:

    wait SECONDS                           sleep between commands
    shot NAME [scale=N] [crop=X,Y,W,H]     a screenshot, as .cache/ctl/NAME.png (crop in full-size pixels, then
                                           scaled down by N); prints its path
    sheet NAME COLS SHOT...                earlier shots tiled into .cache/ctl/NAME.png
    spin NAME [N] [PITCH] [DIST]           N shots (8) round the truck, tiled into one sheet
    circle NAME X Z RADIUS HEIGHT [N] [FOV] N shots (8) round a point on the map from RADIUS m out and HEIGHT m up,
                                           looking at it, tiled (needs the game near there: --spawn)
"""
import json
import math
import os
import socket
import struct
import subprocess
import sys
import time
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, '.cache', 'ctl')
PORT = int(os.environ.get('OFFROAD_CONTROL', '7878'))


def exe():
    for name in ('offroad.exe', 'offroad'):
        path = os.path.join(ROOT, 'build', name)
        if os.path.exists(path):
            return path
    sys.exit('ctl: no build/offroad')


class Game:
    def __init__(self, port, timeout=5.0):
        self.sock = socket.create_connection(('127.0.0.1', port), timeout=timeout)
        self.sock.settimeout(60.0)
        self.buffer = b''

    def send(self, line):
        self.sock.sendall(line.encode() + b'\n')
        while b'\n' not in self.buffer:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError('the game closed the connection')
            self.buffer += chunk
        reply, self.buffer = self.buffer.split(b'\n', 1)
        return reply.decode()


def read_tga(path):
    data = open(path, 'rb').read()
    w, h = struct.unpack('<HH', data[12:16])
    top_first = data[17] & 0x20
    rows = [data[18 + y * w * 4: 18 + (y + 1) * w * 4] for y in range(h)]
    if not top_first:
        rows.reverse()
    return w, h, rows


def write_png(path, w, h, rgb_rows):
    raw = b''.join(b'\0' + row for row in rgb_rows)

    def chunk(kind, body):
        return struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body))
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def to_rgb(rows, x0, y0, w, h, scale):
    out = []
    for y in range(y0, y0 + h - h % scale, scale):
        row = rows[y]
        bgra = row[x0 * 4:(x0 + w) * 4]
        pixels = bytearray()
        for x in range(0, (w - w % scale) * 4, scale * 4):
            pixels += bytes((bgra[x + 2], bgra[x + 1], bgra[x]))
        out.append(bytes(pixels))
    return out


def shot(game, name, scale=1, crop=None):
    os.makedirs(OUT, exist_ok=True)
    tga = os.path.join(OUT, name + '.tga')
    if os.path.exists(tga):
        os.remove(tga)
    reply = game.send('shot ' + tga)
    if reply != 'ok':
        return reply
    deadline = time.time() + 20.0
    while not os.path.exists(tga):
        if time.time() > deadline:
            return 'error: no screenshot (is the game paused or minimised?)'
        time.sleep(0.05)
    w, h, rows = read_tga(tga)
    x0, y0, cw, ch = crop if crop else (0, 0, w, h)
    rgb = to_rgb(rows, x0, y0, min(cw, w - x0), min(ch, h - y0), scale)
    png = os.path.join(OUT, name + '.png')
    write_png(png, len(rgb[0]) // 3, len(rgb), rgb)
    return png


def sheet(name, cols, names):
    tiles = []
    for n in names:
        path = os.path.join(OUT, n + '.tga')
        w, h, rows = read_tga(path)
        tiles.append(to_rgb(rows, 0, 0, w, h, 2 if len(names) <= 4 else 3))
    tw, th = len(tiles[0][0]), len(tiles[0])
    # Every tile to the first's size (the window may have changed size between shots), nearest pixel.
    for i, tile in enumerate(tiles):
        sw, sh = len(tile[0]) // 3, len(tile)
        if (sw * 3, sh) != (tw, th):
            tiles[i] = [b''.join(tile[y * sh // th][(x * sw // (tw // 3)) * 3:(x * sw // (tw // 3)) * 3 + 3] for x in range(tw // 3))
                        for y in range(th)]
    rows_out = []
    for r in range((len(tiles) + cols - 1) // cols):
        for y in range(th):
            rows_out.append(b''.join(tiles[r * cols + c][y] if r * cols + c < len(tiles) else bytes(tw) for c in range(cols)))
    png = os.path.join(OUT, name + '.png')
    write_png(png, tw // 3 * cols, len(rows_out), rows_out)
    return png


def run(game, command):
    words = command.split()
    if not words:
        return ''
    if words[0] == 'wait':
        time.sleep(float(words[1]))
        return 'ok'
    if words[0] == 'shot':
        options = dict(w.split('=', 1) for w in words[2:] if '=' in w)
        crop = tuple(int(v) for v in options['crop'].split(',')) if 'crop' in options else None
        return shot(game, words[1], int(options.get('scale', '1')), crop)
    if words[0] == 'sheet':
        return sheet(words[1], int(words[2]), words[3:])
    if words[0] == 'circle':  # circle NAME X Z RADIUS HEIGHT [N] [FOV]: round a point on the map, looking at it
        name, x, z, radius, height = words[1], float(words[2]), float(words[3]), float(words[4]), words[5]
        count = int(words[6]) if len(words) > 6 else 8
        fov = words[7] if len(words) > 7 else '50'
        names = []
        for i in range(count):
            a = i * 6.2831853 / count
            game.send('look %.1f %s %.1f %.1f 0 %.1f %s' % (x + radius * math.sin(a), height, z + radius * math.cos(a), x, z, fov))
            time.sleep(1.2)  # the ground and scenery stream in round the new eye
            names.append('%s_%d' % (name, i))
            shot(game, names[-1])
        game.send('follow')
        return sheet(name, 4, names)
    if words[0] == 'spin':
        name = words[1]
        count = int(words[2]) if len(words) > 2 else 8
        pitch = words[3] if len(words) > 3 else '0.15'
        dist = words[4] if len(words) > 4 else '10'
        names = []
        for i in range(count):
            game.send('orbit %.4f %s %s' % (i * 6.2831853 / count, pitch, dist))
            time.sleep(0.4)  # the chase camera eases round
            names.append('%s_%d' % (name, i))
            shot(game, names[-1])
        game.send('orbit 0 0.29 9.4')
        return sheet(name, 4, names)
    return game.send(command)


def launch(args):
    env = dict(os.environ)
    env['OFFROAD_CONTROL'] = str(PORT)
    argv = [exe()]
    i = 0
    while i < len(args):
        a = args[i]
        if a in ('--map', '--vehicle'):
            argv += [a, args[i + 1]]
            i += 2
        elif a == '--spawn':
            argv += [a, args[i + 1], args[i + 2]]
            i += 3
        elif a == '--env':
            k, v = args[i + 1].split('=', 1)
            env[k] = v
            i += 2
        else:
            sys.exit('ctl: launch doesn\'t take ' + a)
    os.makedirs(OUT, exist_ok=True)
    log = open(os.path.join(OUT, 'offroad.log'), 'w')
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == 'nt' else 0
    process = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, creationflags=flags,
                               start_new_session=os.name != 'nt')
    open(os.path.join(OUT, 'pid'), 'w').write(str(process.pid))
    deadline = time.time() + 180.0
    game = None
    while time.time() < deadline:
        if process.poll() is not None:
            sys.exit('ctl: the game exited (%d); see .cache/ctl/offroad.log' % process.returncode)
        try:
            game = game or Game(PORT, timeout=1.0)
            state = json.loads(game.send('state'))
            if not state['loading'] and not state['title']:
                print(json.dumps(state))
                return
        except (OSError, ValueError):
            game = None
        time.sleep(0.5)
    sys.exit('ctl: not loaded after 180 s')


def kill():
    path = os.path.join(OUT, 'pid')
    if not os.path.exists(path):
        sys.exit('ctl: no pid file')
    pid = int(open(path).read())
    if os.name == 'nt':
        subprocess.run(['taskkill', '/F', '/PID', str(pid)], capture_output=True)
    else:
        os.kill(pid, 9)
    os.remove(path)
    print('killed', pid)


def main():
    args = sys.argv[1:]
    if not args or args[0] in ('-h', '--help'):
        print(__doc__)
        return
    if args[0] == 'launch':
        launch(args[1:])
        return
    if args[0] == 'kill':
        kill()
        return
    game = Game(PORT)
    for command in args:
        print(run(game, command))


if __name__ == '__main__':
    main()
