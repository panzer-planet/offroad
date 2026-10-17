# film.py NAME T1 T2 ...: once the N1 stage's cape has loaded, shots at those seconds into it, tiled into NAME.png.
import json, sys, time
sys.path.insert(0, 'tools')
import ctl
g = ctl.Game(7878)
while True:
    s = json.loads(g.send('state'))
    if s.get('map') == 'cape' and not s.get('loading') and not s.get('title'):
        break
    time.sleep(0.2)
start = time.time()
names = []
for i, t in enumerate(map(float, sys.argv[2:])):
    while time.time() - start < t:
        time.sleep(0.02)
    names.append('%s_%d' % (sys.argv[1], i))
    g.send('shot ' + ctl.os.path.join(ctl.OUT, names[-1] + '.tga'))
time.sleep(1.0)
print(ctl.sheet(sys.argv[1], 4, names))
