import json, math, random, sys

style = sys.argv[1] if len(sys.argv) > 1 else "forest"
seed = int(sys.argv[2]) if len(sys.argv) > 2 else 7
out = sys.argv[3] if len(sys.argv) > 3 else "scenario.json"
rnd = random.Random(seed)
START, GOAL, CRUISE = (0.0, 0.0), (0.0, 240.0), 15.0
obs = []


def free(x, y, rad, gap):
    if math.hypot(x - START[0], y - START[1]) < 25 + rad:
        return False
    if math.hypot(x - GOAL[0], y - GOAL[1]) < 15 + rad:
        return False
    for o in obs:
        if math.hypot(x - o["x"], y - o["y"]) < rad + o["rad"] + gap:
            return False
    return True


def add_cylinders(n, gap):
    count, tries = 0, 0
    while count < n and tries < 30000:
        tries += 1
        x, y = rnd.uniform(-120, 120), rnd.uniform(30, 270)
        r = rnd.uniform(1.5, 3.5)
        if free(x, y, r, gap):
            h = rnd.choice([rnd.uniform(5, 9), rnd.uniform(18, 40), rnd.uniform(18, 40)])
            obs.append({"type": "cylinder", "x": round(x, 1), "y": round(y, 1),
                        "r": round(r, 1), "h": round(h, 1), "rad": r})
            count += 1


def add_city(skip):
    pitch = 36
    for gx in range(-3, 4):
        for gy in range(1, 7):
            if rnd.random() < skip:
                continue
            cx = gx * pitch + rnd.uniform(-2, 2)
            cy = 30 + gy * pitch + rnd.uniform(-2, 2)
            sx, sy = rnd.uniform(14, 22), rnd.uniform(14, 22)
            rad = math.hypot(sx, sy) / 2
            if free(cx, cy, rad, 0):
                obs.append({"type": "box", "x": round(cx, 1), "y": round(cy, 1),
                            "sx": round(sx, 1), "sy": round(sy, 1),
                            "h": round(rnd.uniform(12, 45), 1), "rad": rad})


if style == "city":
    add_city(0.2)
elif style == "mixed":
    add_cylinders(30, 8)
    add_city(0.55)
else:
    add_cylinders(70, 7)

json.dump({"name": style, "start": list(START), "goal": list(GOAL),
           "cruise_alt": CRUISE, "obstacles": obs}, open(out, "w"))
print("scenario '%s': %d obstacles" % (style, len(obs)))
