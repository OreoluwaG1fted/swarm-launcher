import re
import shutil
import sys

root = sys.argv[1]
N = int(sys.argv[2])
world = root + "/worlds/iris_swarm.sdf"

LIDAR = """
    <link name="lidar_link">
      <pose>0 0 0.12 0 0 0</pose>
      <inertial><mass>0.02</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <visual name="lidar_visual">
        <geometry><cylinder><radius>0.04</radius><length>0.06</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="lidar" type="gpu_lidar">
        <topic>TOPIC</topic>
        <update_rate>5</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <gz_frame_id>FRAME</gz_frame_id>
        <lidar>
          <scan>
            <horizontal><samples>180</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
            <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
          </scan>
          <range><min>0.3</min><max>30.0</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.01</stddev></noise>
        </lidar>
      </sensor>
    </link>
    <joint name="lidar_joint" type="fixed"><parent>PARENT</parent><child>lidar_link</child></joint>
"""

wt = open(world).read()
for i in range(1, N + 1):
    orig = "iris_with_ardupilot" + ("" if i == 1 else "_%d" % i)
    new = "iris_with_lidar_%d" % i
    src, dst = root + "/models/" + orig, root + "/models/" + new
    shutil.rmtree(dst, ignore_errors=True)
    shutil.copytree(src, dst)
    path = dst + "/model.sdf"
    text = open(path).read()
    text, n = re.subn(r'<model\s+name=["\']' + orig + r'["\']', '<model name="%s"' % new, text, count=1)
    if n != 1:
        sys.exit("could not find the model name in " + path)
    parent = "base_link" if re.search(r'<link\s+name=["\']base_link["\']', text) else "iris_with_standoffs::base_link"
    block = LIDAR.replace("PARENT", parent).replace("TOPIC", "scan%d" % i).replace("FRAME", "lidar_link%d" % i)
    idx = text.rfind("</model>")
    text = text[:idx] + block + text[idx:]
    open(path, "w").write(text)
    cfg = dst + "/model.config"
    cfg_text = open(cfg).read().replace("<name>%s</name>" % orig, "<name>%s</name>" % new)
    open(cfg, "w").write(cfg_text)
    old_uri = "model://%s<" % orig
    if old_uri in wt:
        wt = wt.replace(old_uri, "model://%s<" % new, 1)
        print("drone %d -> %s (joint parent %s)" % (i, new, parent))
    else:
        print("WARNING: drone %d include not found in the world file" % i)
if "gz-sim-sensors-system" not in wt:
    wt = wt.replace("</world>", '  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>\n  </world>')
    print("world: added the sensors system")
open(world, "w").write(wt)
