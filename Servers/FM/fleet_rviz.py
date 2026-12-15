"""RViz 하나로 로봇 여러 대 보기 (관제 PC, rviz.sh 가 Docker 안에서 켬, 12-15)
  python3 fleet_rviz.py 1,2        (ROS_DOMAIN_ID · FLEET_MAP 은 밖에서)
- 로봇마다 따로인 /mateN/tf · tf_static 을 /tf · /tf_static 으로 합침 (프레임 앞에 mateN/, map 은 그대로)
- 고른 로봇만 넣은 RViz 설정을 /tmp 에 만들고 rviz2 를 켬
보이는 것: 확정 지도 (FLEET_MAP 파일을 직접 띄움, /fleet/map) · 관제 그래프 (/fm/graph) · 관제 예약 (/fm/mapf)
          로봇 위치 (/mateN/robot_pose → 핑키 3D 모델 · 이름, /fleet/robots. farmmate_msgs 가 있을 때)
          노드 예약 (관제 /fm/reserve: 로봇이 잡은 노드 · 남은 경로 · 기다리는 노드)
          로봇마다 몸 모양 (footprint, 바구니 포함) · Nav2 경로 · 라이다 · AMCL 입자 (실제 로봇 Nav2 가 켜져 있을 때)
          로봇마다 비용 지도 global · local (꺼 둠, 체크하면 보임)
- 로봇이 번호 없는 프레임(odom · 라이다)으로 보내는 라이다 · local costmap 은 프레임 앞에 mateN/ 을 붙여 /fleet/mateN/… 으로 다시 보냄"""
import math, os, subprocess, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
try:
    from farmmate_msgs.msg import RobotPose
except ImportError:                                  # 메시지 빌드가 없으면 로봇 위치만 빼고 켬
    RobotPose = None

COL = {1: "230; 38; 31", 2: "10; 92; 255", 3: "224; 161; 0", 4: "0; 161; 89"}   # 관제 웹 · 마커와 같은 색 (1 빨강 · 2 파랑 · 3 노랑 · 4 초록)
MESH = os.environ.get("FLEET_MESH", "package://pinky_description/meshes/visual/base_link.dae")   # 빈 값 = 상자
RGB = {i: tuple(int(v) / 255 for v in c.split(";")) for i, c in COL.items()}
LATCH = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
TL = "Durability Policy: Transient Local, Reliability Policy: Reliable"
VO = "Durability Policy: Volatile, Reliability Policy: Reliable"


def tools(ids):
    """로봇마다 2D Pose Estimate · 2D Goal Pose (툴바 왼쪽부터 mate 번호 순). 이름표 /mateN 으로 보냄 (기본 /goal_pose 는 로봇이 못 받음)"""
    t = []
    for i in ids:
        t.append(f"""    - Class: rviz_default_plugins/SetInitialPose
      Topic: {{Value: /mate{i}/initialpose}}
    - Class: rviz_default_plugins/SetGoal
      Topic: {{Value: /mate{i}/goal_pose}}""")
    return "\n".join(t)


def config(ids):
    d = [f"""    - Class: rviz_default_plugins/Map
      Name: Map
      Alpha: 0.8
      Topic: {{Value: /fleet/map, {TL}, Depth: 1}}
    - Class: rviz_default_plugins/Map
      Name: Robot Map (Nav2)
      Enabled: false
      Alpha: 0.5
      Topic: {{Value: /mate{ids[0]}/map, {TL}, Depth: 1}}
    - Class: rviz_default_plugins/MarkerArray
      Name: Robots
      Topic: {{Value: /fleet/robots, {VO}, Depth: 5}}
    - Class: rviz_default_plugins/MarkerArray
      Name: FM Graph
      Topic: {{Value: /fm/graph, {TL}, Depth: 5}}
    - Class: rviz_default_plugins/MarkerArray
      Name: FM Reservation
      Topic: {{Value: /fm/reserve, {VO}, Depth: 5}}
    - Class: rviz_default_plugins/MarkerArray
      Name: FM MAPF Plan
      Enabled: false
      Topic: {{Value: /fm/mapf, {TL}, Depth: 5}}"""]
    for i in ids:
        c = COL.get(i, "200; 200; 200")
        d.append(f"""    - Class: rviz_default_plugins/Polygon
      Name: mate{i} Footprint
      Color: {c}
      Topic: {{Value: /mate{i}/global_costmap/published_footprint, {VO}, Depth: 5}}
    - Class: rviz_default_plugins/Path
      Name: mate{i} Global Plan
      Enabled: false
      Color: {c}
      Alpha: 0.6
      Line Width: 0.008
      Line Style: Billboards
      Topic: {{Value: /mate{i}/plan, {VO}, Depth: 5}}
    - Class: rviz_default_plugins/LaserScan
      Name: mate{i} LaserScan
      Color Transformer: FlatColor
      Color: {c}
      Size (m): 0.02
      Topic: {{Value: /fleet/mate{i}/scan, Durability Policy: Volatile, Reliability Policy: Best Effort, Depth: 5}}
    - Class: rviz_default_plugins/PoseArray
      Name: mate{i} Amcl Particle Swarm
      Enabled: false
      Color: {c}
      Topic: {{Value: /mate{i}/particle_cloud, Durability Policy: Volatile, Reliability Policy: Best Effort, Depth: 5}}
    - Class: rviz_default_plugins/Map
      Name: mate{i} Global Costmap
      Enabled: false
      Color Scheme: costmap
      Alpha: 0.5
      Topic: {{Value: /mate{i}/global_costmap/costmap, {TL}, Depth: 1}}
    - Class: rviz_default_plugins/Map
      Name: mate{i} Local Costmap
      Enabled: false
      Color Scheme: costmap
      Alpha: 0.6
      Topic: {{Value: /fleet/mate{i}/local_costmap, {TL}, Depth: 1}}""")
    return f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
{chr(10).join(d)}
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 10
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Measure
{tools(ids)}
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Current View
      Scale: 260
      X: 1.22
      Y: 1.36
      Angle: 0
Window Geometry:
  Width: 1300
  Height: 950
"""


class Merge(Node):
    def __init__(self, ids, map_yaml):
        super().__init__("fleet_rviz")
        self.tf = self.create_publisher(TFMessage, "/tf", 100)
        self.tfs = self.create_publisher(TFMessage, "/tf_static", LATCH)
        self.static = {}
        for i in ids:
            self.create_subscription(TFMessage, f"/mate{i}/tf", lambda m, i=i: self.tf.publish(self._pre(m, i)), 100)
            self.create_subscription(TFMessage, f"/mate{i}/tf_static", lambda m, i=i: self._st(m, i), LATCH)
        COST = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.relay = []
        for i in ids:                                    # 번호 없는 프레임(odom · 라이다) → mateN/… 붙여 다시 보냄
            self._relay(LaserScan, f"/mate{i}/scan", f"/fleet/mate{i}/scan", i, qos_profile_sensor_data, qos_profile_sensor_data)
            self._relay(OccupancyGrid, f"/mate{i}/local_costmap/costmap", f"/fleet/mate{i}/local_costmap", i, COST, COST)
            self._relay(OccupancyGridUpdate, f"/mate{i}/local_costmap/costmap_updates", f"/fleet/mate{i}/local_costmap_updates", i, 10, 10)
        self.poses = {}
        if RobotPose is not None:
            for i in ids:
                self.create_subscription(RobotPose, f"/mate{i}/robot_pose", lambda m, i=i: self.poses.__setitem__(i, m), qos_profile_sensor_data)   # 로봇은 best effort 로 보냄
            self.mk = self.create_publisher(MarkerArray, "/fleet/robots", 10)
            self.create_timer(0.2, self._robots)
        self.map_pub = self.create_publisher(OccupancyGrid, "/fleet/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        if map_yaml:
            self.map_pub.publish(load_map(map_yaml))

    def _robots(self):
        """로봇 위치 보고 자리에 핑키 3D 모델 (pinky_description base_link.dae) + 이름"""
        arr = MarkerArray()
        for i, p in self.poses.items():
            r, g, b = RGB.get(i, (0.8, 0.8, 0.8))
            q = (math.sin(p.yaw / 2), math.cos(p.yaw / 2))
            m = Marker(); m.header.frame_id = "map"; m.ns, m.id = "model", i
            if MESH:
                m.type, m.mesh_resource, m.mesh_use_embedded_materials = Marker.MESH_RESOURCE, MESH, False   # 로봇 색으로 칠함
                m.scale.x = m.scale.y = m.scale.z = 1.0
                m.pose.position.z = 0.028                    # base_footprint → base_link (URDF)
            else:                                            # 모델 파일이 없으면 몸 크기 상자
                m.type = Marker.CUBE; m.scale.x = m.scale.y = 0.11; m.scale.z = 0.08; m.pose.position.z = 0.04
            m.pose.position.x, m.pose.position.y = float(p.x), float(p.y)
            m.pose.orientation.z, m.pose.orientation.w = q
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, (1.0 if p.localized else 0.35)
            t = Marker(); t.header.frame_id = "map"; t.ns, t.id, t.type = "name", i, Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = float(p.x), float(p.y), 0.25
            t.scale.z = 0.08; t.color.r, t.color.g, t.color.b, t.color.a = r, g, b, 1.0
            t.text = f"mate{i}" + ("" if p.localized else " ?")
            arr.markers += [m, t]
        self.mk.publish(arr)

    def _relay(self, typ, src, dst, i, qin, qout):
        pub = self.create_publisher(typ, dst, qout)
        def cb(m):
            m.header.frame_id = self._f(m.header.frame_id, i)
            pub.publish(m)
        self.relay.append(self.create_subscription(typ, src, cb, qin))

    @staticmethod
    def _f(name, i):
        name = name.lstrip("/")
        return name if name in ("map", "") else f"mate{i}/{name}"

    def _pre(self, m, i):
        for t in m.transforms:
            t.header.frame_id, t.child_frame_id = self._f(t.header.frame_id, i), self._f(t.child_frame_id, i)
        return m

    def _st(self, m, i):
        for t in self._pre(m, i).transforms:
            self.static[t.child_frame_id] = t
        self.tfs.publish(TFMessage(transforms=list(self.static.values())))


def load_map(yaml_path):
    """지도 yaml + pgm(P5) → OccupancyGrid (다른 라이브러리 없이)"""
    y = {}
    for line in open(yaml_path):
        if ":" in line and not line.lstrip().startswith("#"):
            k, v = line.split(":", 1); y[k.strip()] = v.split("#")[0].strip()
    img = os.path.join(os.path.dirname(yaml_path), y["image"].strip("'\""))
    raw = open(img, "rb").read()
    head, k = [], 0
    while len(head) < 4:                                 # P5 w h max (주석 줄 건너뜀)
        while raw[k:k + 1].isspace(): k += 1
        if raw[k:k + 1] == b"#":
            k = raw.index(b"\n", k); continue
        e = k
        while not raw[e:e + 1].isspace(): e += 1
        head.append(raw[k:e]); k = e
    w, h = int(head[1]), int(head[2]); px = raw[k + 1:k + 1 + w * h]
    neg = y.get("negate", "0") == "1"
    g = OccupancyGrid(); g.header.frame_id = "map"
    g.info.resolution = float(y["resolution"]); g.info.width, g.info.height = w, h
    o = [float(v) for v in y["origin"].strip("[]").split(",")]
    g.info.origin.position.x, g.info.origin.position.y = o[0], o[1]; g.info.origin.orientation.w = 1.0
    lut = []
    for v in range(256):
        v = 255 - v if neg else v
        lut.append(100 if v < 128 else (0 if v > 200 else -1))
    data = []
    for row in range(h - 1, -1, -1):                      # pgm 은 위에서부터, 지도는 아래에서부터
        data.extend(lut[b] for b in px[row * w:(row + 1) * w])
    g.data = data
    return g


def main():
    ids = [int(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "1,2").replace(" ", ",").split(",") if x]
    path = f"/tmp/fleet_rviz_{os.getuid()}.rviz"
    open(path, "w").write(config(ids))
    print(f"[rviz] 로봇 {', '.join(f'mate{i}' for i in ids)} · 도메인 {os.environ.get('ROS_DOMAIN_ID', '0')} · 설정 {path}", flush=True)
    rv = subprocess.Popen(["rviz2", "-d", path])
    rclpy.init()
    m = os.environ.get("FLEET_MAP", "")
    if m and not os.path.isfile(m):
        print(f"[rviz] 지도 파일 없음 → 지도 빼고 켬: {m}", flush=True); m = ""
    if RobotPose is None:
        print("[rviz] farmmate_msgs 없음 → 로봇 위치 표시 빼고 켬 (로봇은 ./farmmate/build.sh 먼저)", flush=True)
    n = Merge(ids, m)
    try:
        while rv.poll() is None:
            rclpy.spin_once(n, timeout_sec=0.2)
    except KeyboardInterrupt:
        rv.terminate()


if __name__ == "__main__":
    main()
