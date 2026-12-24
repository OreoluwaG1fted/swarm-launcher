import json, sys

world_path, scen_path = sys.argv[1], sys.argv[2]
sc = json.load(open(scen_path))
parts = []
for i, o in enumerate(sc["obstacles"]):
    h = o["h"]
    x, y = o["x"], o["y"]
    if o["type"] == "cylinder":
        geom = "<cylinder><radius>%.2f</radius><length>%.2f</length></cylinder>" % (o["r"], h)
        color = "0.18 0.45 0.18 1"
    else:
        geom = "<box><size>%.2f %.2f %.2f</size></box>" % (o["sx"], o["sy"], h)
        color = "0.55 0.55 0.58 1"
    parts.append(
        '    <model name="obs_%d"><static>true</static><pose>%s %s %.2f 0 0 0</pose>'
        '<link name="link"><collision name="c"><geometry>%s</geometry></collision>'
        '<visual name="v"><geometry>%s</geometry><material><ambient>%s</ambient>'
        '<diffuse>%s</diffuse></material></visual></link></model>'
        % (i, x, y, h / 2, geom, geom, color, color))
text = open(world_path).read()
text = text.replace("</world>", "\n".join(parts) + "\n  </world>")
open(world_path, "w").write(text)
print("added %d obstacles to the world" % len(parts))
