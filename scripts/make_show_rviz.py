import os
import sys

TEMPLATE = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.35
      Cell Size: 10
      Class: rviz_default_plugins/Grid
      Color: 90; 90; 110
      Enabled: true
      Line Style:
        Line Width: 0.03
        Value: Lines
      Name: Ground grid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 30
        Z: 0
      Plane: XY
      Plane Cell Count: 30
      Reference Frame: <Fixed Frame>
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: Show
      Namespaces: {}
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /show/markers
      Value: true
  Enabled: true
  Global Options:
    Background Color: 5; 5; 15
    Fixed Frame: world
    Frame Rate: 15
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 150
      Focal Point:
        X: 0
        Y: 60
        Z: %s
      Name: Current View
      Pitch: %s
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz)
      Yaw: -1.5708
Window Geometry:
  Height: 900
  Width: 1400
"""
out = sys.argv[1]
for name, z, pitch in (("show_front.rviz", 35, 0.2), ("show_top.rviz", 0, 1.5)):
    open(os.path.join(out, name), "w").write(TEMPLATE % (z, pitch))
print("wrote the two RViz views")
