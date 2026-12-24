import sys

N = int(sys.argv[1])
out = sys.argv[2]
COLORS = ["255; 40; 40", "40; 160; 255", "40; 220; 90", "255; 200; 40", "200; 80; 255",
          "255; 120; 200", "120; 255; 255", "255; 160; 80", "160; 160; 255", "200; 255; 120"]


def scan(i):
    return ("    - Alpha: 1\n      Class: rviz_default_plugins/LaserScan\n      Color: " + COLORS[(i - 1) % 10] + "\n"
            "      Color Transformer: FlatColor\n      Decay Time: 1\n      Enabled: true\n      Name: Lidar %d\n"
            "      Size (m): 0.4\n      Style: Flat Squares\n      Topic:\n        Depth: 5\n"
            "        Durability Policy: Volatile\n        History Policy: Keep Last\n"
            "        Reliability Policy: Best Effort\n        Value: /lidar%d\n"
            "      Use Fixed Frame: true\n      Value: true\n") % (i, i)


def markers(name, topic, on):
    flag = "true" if on else "false"
    return ("    - Class: rviz_default_plugins/MarkerArray\n      Enabled: %s\n      Name: %s\n      Namespaces: {}\n"
            "      Topic:\n        Depth: 5\n        Durability Policy: Volatile\n        History Policy: Keep Last\n"
            "        Reliability Policy: Reliable\n        Value: %s\n      Value: %s\n") % (flag, name, topic, flag)


HEAD = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.5
      Cell Size: 20
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Line Style:
        Line Width: 0.03
        Value: Lines
      Name: Grid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 20
      Reference Frame: <Fixed Frame>
      Value: true
    - Alpha: 0.8
      Class: rviz_default_plugins/Map
      Color Scheme: map
      Enabled: true
      Name: Shared map
      Topic:
        Depth: 1
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map
      Value: true
"""
TAIL = """  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/SetGoal
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /goal_pose
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 300
      Focal Point:
        X: 0
        Y: 100
        Z: 0
      Name: Current View
      Pitch: 1.0
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz)
      Yaw: 0.785
Window Geometry:
  Height: 900
  Width: 1400
"""
body = HEAD
for i in range(1, N + 1):
    body += scan(i)
body += markers("Detected obstacles", "/swarm/revealed", True)
body += markers("True obstacles (hidden)", "/swarm/obstacles", False)
body += markers("Swarm", "/swarm/markers", True)
open(out, "w").write(body + TAIL)
print("wrote", out)
