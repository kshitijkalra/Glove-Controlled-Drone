import os, re, random
random.seed(7)
src = os.path.expanduser('~/ardupilot_gazebo/worlds/iris_runway.sdf')
dst = os.path.expanduser('~/ardupilot_gazebo/worlds/city.sdf')
text = open(src).read()

N = 6            # city is (2N+1) x (2N+1) blocks. Lower to 5 or 4 if Gazebo lags
P = 34           # spacing between buildings (m); smaller = denser
CLEAR = 20       # free square around the drone start (m)
FLOOR = 3.5
WINDOWS = True   # set False if Gazebo gets slow

WALLS = ["0.75 0.72 0.65 1", "0.6 0.6 0.65 1", "0.8 0.55 0.45 1", "0.85 0.85 0.8 1", "0.5 0.55 0.6 1"]
GLASS = "0.12 0.25 0.4 1"
RAIL = "0.25 0.25 0.25 1"
ROAD = "0.15 0.15 0.15 1"
GRASS = "0.28 0.42 0.2 1"

def vis(name, x, y, z, sx, sy, sz, color):
    return (f"<visual name='{name}'><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose>"
            f"<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>"
            f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>")

def building(name, x, y, s, h, color):
    v = [vis('body', 0, 0, 0, s, s, h, color)]
    col = f"<collision name='body_c'><geometry><box><size>{s} {s} {h}</size></box></geometry></collision>"
    if WINDOWS:
        w = s * 0.7
        for f in range(int((h - 2) // FLOOR)):
            z = 2.2 + f * FLOOR - h / 2
            v.append(vis(f"wx{f}", s / 2, 0, z, 0.1, w, 1.6, GLASS))
            v.append(vis(f"wX{f}", -s / 2, 0, z, 0.1, w, 1.6, GLASS))
            v.append(vis(f"wy{f}", 0, s / 2, z, w, 0.1, 1.6, GLASS))
            v.append(vis(f"wY{f}", 0, -s / 2, z, w, 0.1, 1.6, GLASS))
    half = s / 2 - 0.2
    top = h / 2
    for k, zr in enumerate((0.5, 1.0)):
        v.append(vis(f"rail_a{k}", 0, half, top + zr, s - 0.4, 0.08, 0.08, RAIL))
        v.append(vis(f"rail_b{k}", 0, -half, top + zr, s - 0.4, 0.08, 0.08, RAIL))
        v.append(vis(f"rail_c{k}", half, 0, top + zr, 0.08, s - 0.4, 0.08, RAIL))
        v.append(vis(f"rail_d{k}", -half, 0, top + zr, 0.08, s - 0.4, 0.08, RAIL))
    p = 0
    for sx in (-1, 1):
        for sy in (-1, 1):
            v.append(vis(f"post{p}", sx * half, sy * half, top + 0.55, 0.15, 0.15, 1.1, RAIL))
            p += 1
    return (f"<model name='{name}'><static>true</static><pose>{x} {y} {h / 2:.2f} 0 0 0</pose>"
            f"<link name='l'>{col}{''.join(v)}</link></model>")

# remove the runway model from the world
pat = re.compile(r"<include>(?:(?!</include>).)*?model://runway(?:(?!</include>).)*?</include>", re.S)
text, removed = pat.subn("", text)
print("runway removed" if removed else "WARNING: runway include not found, it is still in the world")

out = []
# ground plane (solid) so the drone doesn't fall
out.append("<model name='ground'><static>true</static><pose>0 0 -0.1 0 0 0</pose><link name='l'>"
           "<collision name='c'><geometry><box><size>1400 1400 0.2</size></box></geometry></collision>"
           + vis('v', 0, 0, 0, 1400, 1400, 0.2, GRASS) + "</link></model>")

count = 0
for i in range(-N, N + 1):
    for j in range(-N, N + 1):
        x, y = i * P, j * P
        if abs(x) < CLEAR and abs(y) < CLEAR:
            continue
        s = random.randint(14, 20)
        h = random.choice([10, 14, 21, 28, 35])
        out.append(building(f"bld_{i + N}_{j + N}", x, y, s, h, random.choice(WALLS)))
        count += 1

roads = []
r = 0
for k in range(-N - 1, N + 1):
    pos = (k + 0.5) * P
    for m in range(-N, N + 1):
        roads.append(vis(f"ra{r}", pos, m * P, 0.02, 8, P, 0.04, ROAD)); r += 1
        roads.append(vis(f"rb{r}", m * P, pos, 0.02, P, 8, 0.04, ROAD)); r += 1
out.append(f"<model name='roads'><static>true</static><link name='l'>{''.join(roads)}</link></model>")

idx = text.rfind("</world>")
open(dst, "w").write(text[:idx] + "".join(out) + "\n" + text[idx:])
print("created", dst, "with", count, "buildings")
