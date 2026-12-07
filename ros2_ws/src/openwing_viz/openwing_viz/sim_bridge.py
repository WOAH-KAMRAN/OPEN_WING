#!/usr/bin/env python3
"""OpenWing SITL -> RViz2 bridge.

Receives the simulator's JSON state stream (`openwing_sim --viz PORT`) on UDP and publishes:

  TF        map -> ow/truth       true aircraft pose (ENU, origin = launch point)
            map -> ow/estimate    firmware estimate: AHRS attitude at GPS position + baro altitude
  /openwing/markers      MarkerArray: both aircraft, home, mission, loiter/RTL circle, wind, HUD text
  /openwing/path_truth   nav_msgs/Path of the true trajectory
  /openwing/path_gps     nav_msgs/Path of the firmware's GPS fixes

Simulator frame: NED metres + height above ground, aerospace Euler angles (deg).
ROS frame (REP 103): map = ENU, body = FLU.  x_enu = e, y_enu = n, z = alt;
yaw_enu = 90 deg - yaw, pitch_flu = -pitch, roll_flu = roll.

Run without building:  source /opt/ros/humble/setup.bash && python3 sim_bridge.py
"""
import json
import math
import socket

import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

TRUTH = 'ow/truth'
EST = 'ow/estimate'


def quat_from_aero(roll_deg, pitch_deg, yaw_deg):
    """Aerospace NED/FRD Euler angles -> ROS ENU/FLU quaternion (x, y, z, w)."""
    r = math.radians(roll_deg)
    p = -math.radians(pitch_deg)
    y = math.radians(90.0 - yaw_deg)
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def val(s, key, default=0.0):
    """Numeric field; the simulator sends null for NaN."""
    v = s.get(key)
    return default if v is None else float(v)


def enu(n, e, alt):
    return Point(x=float(e), y=float(n), z=float(alt))


class SimBridge(Node):
    def __init__(self):
        super().__init__('openwing_sim_bridge')
        self.declare_parameter('port', 14660)
        self.declare_parameter('bind', '127.0.0.1')
        self.declare_parameter('aircraft_scale', 4.0)   # draw the 1.4 m aircraft bigger
        self.declare_parameter('path_max_points', 20000)
        self.declare_parameter('path_min_step_m', 1.0)
        port = self.get_parameter('port').value
        bind = self.get_parameter('bind').value
        self.scale = float(self.get_parameter('aircraft_scale').value)
        self.path_max = int(self.get_parameter('path_max_points').value)
        self.path_step = float(self.get_parameter('path_min_step_m').value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind, port))
        self.sock.setblocking(False)

        self.tf = TransformBroadcaster(self)
        self.pub_markers = self.create_publisher(MarkerArray, '/openwing/markers', 10)
        self.pub_path = self.create_publisher(Path, '/openwing/path_truth', 10)
        self.pub_gps = self.create_publisher(Path, '/openwing/path_gps', 10)
        self.path = Path()
        self.path.header.frame_id = 'map'
        self.gps_path = Path()
        self.gps_path.header.frame_id = 'map'
        self.run = None
        self.run_seen = None
        self.last_path_pub = None
        self.static_markers = self.aircraft_markers(TRUTH, 'truth', rgba(0.85, 0.85, 0.9), 0) + \
            self.aircraft_markers(EST, 'estimate', rgba(1.0, 0.55, 0.1, 0.55), 100)
        self.create_timer(0.01, self.poll)
        self.get_logger().info(f'listening on udp://{bind}:{port}  (openwing_sim --viz {port} -r ...)')

    # ---- receive -----------------------------------------------------------------------
    def poll(self):
        latest = None
        while True:
            try:
                data = self.sock.recv(65535)
            except BlockingIOError:
                break
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            if msg.get('type') == 'state' and self.accept(msg):
                self.on_state(msg)
                latest = msg
        if latest is None:
            return
        self.publish_markers(latest)
        now = self.get_clock().now()
        if self.last_path_pub is None or (now - self.last_path_pub).nanoseconds > 0.5e9:
            self.last_path_pub = now
            stamp = now.to_msg()
            self.path.header.stamp = stamp
            self.gps_path.header.stamp = stamp
            self.pub_path.publish(self.path)
            self.pub_gps.publish(self.gps_path)

    def accept(self, s):
        """Follow one simulator run: the newest one, or an older one if the newest went quiet."""
        run = s.get('run', 0)
        now = self.get_clock().now()
        quiet = self.run_seen is None or (now - self.run_seen).nanoseconds > 2e9
        if run != self.run and (self.run is None or run > self.run or quiet):
            if self.run is not None:
                self.get_logger().info('new simulator run: clearing paths')
            self.run = run
            self.path.poses.clear()
            self.gps_path.poses.clear()
            self.publish_markers(None, clear=True)
        if run != self.run:
            return False
        self.run_seen = now
        return True

    def on_state(self, s):
        stamp = self.get_clock().now().to_msg()

        truth_pos = enu(s['n'], s['e'], s['alt'])
        if s.get('gps_fix') and s.get('gps'):
            est_pos = enu(s['gps'][0], s['gps'][1], val(s, 'est_alt', s['alt']))
        else:  # no fix: show the estimated attitude on top of the true position
            est_pos = enu(s['n'], s['e'], val(s, 'est_alt', s['alt']))
        self.send_tf(TRUTH, truth_pos, quat_from_aero(s['roll'], s['pitch'], s['yaw']), stamp)
        self.send_tf(EST, est_pos, quat_from_aero(s['est_roll'], s['est_pitch'], s['est_yaw']), stamp)

        self.append(self.path, truth_pos, stamp)
        if s.get('gps_fix') and s.get('gps'):
            self.append(self.gps_path, enu(s['gps'][0], s['gps'][1], val(s, 'est_alt', s['alt'])), stamp)

    def send_tf(self, child, pos, q, stamp):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'map'
        tf.child_frame_id = child
        tf.transform.translation.x = pos.x
        tf.transform.translation.y = pos.y
        tf.transform.translation.z = pos.z
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
        self.tf.sendTransform(tf)

    def append(self, path, p, stamp):
        if path.poses:
            q = path.poses[-1].pose.position
            if (q.x - p.x) ** 2 + (q.y - p.y) ** 2 + (q.z - p.z) ** 2 < self.path_step ** 2:
                return
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = stamp
        ps.pose.position = p
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)
        if len(path.poses) > self.path_max:
            del path.poses[: len(path.poses) - self.path_max]

    # ---- markers -----------------------------------------------------------------------
    def marker(self, frame, ns, mid, mtype, color):
        m = Marker()
        m.header.frame_id = frame
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.color = color
        m.pose.orientation.w = 1.0
        m.frame_locked = True
        return m

    def aircraft_markers(self, frame, ns, color, base):
        """Simple high-wing trainer from boxes, FLU body frame, nose along +x."""
        k = self.scale
        parts = [  # (x, y, z, sx, sy, sz)
            (0.05, 0.0, 0.0, 1.00, 0.10, 0.11),   # fuselage
            (0.15, 0.0, 0.06, 0.24, 1.40, 0.02),  # wing
            (-0.50, 0.0, 0.0, 0.14, 0.48, 0.015),  # horizontal tail
            (-0.50, 0.0, 0.09, 0.16, 0.015, 0.18),  # fin
            (0.56, 0.0, 0.0, 0.01, 0.22, 0.02),   # propeller
        ]
        out = []
        for i, (x, y, z, sx, sy, sz) in enumerate(parts):
            m = self.marker(frame, ns, base + i, Marker.CUBE, color)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x * k, y * k, z * k
            m.scale.x, m.scale.y, m.scale.z = sx * k, sy * k, sz * k
            out.append(m)
        return out

    def publish_markers(self, s, clear=False):
        arr = MarkerArray()
        if clear:
            m = Marker()
            m.action = Marker.DELETEALL
            arr.markers.append(m)
            self.pub_markers.publish(arr)
            return
        arr.markers.extend(self.static_markers)

        # Home
        home = self.marker('map', 'home', 0, Marker.CYLINDER, rgba(0.1, 0.9, 0.2, 0.8))
        if s.get('home'):
            home.pose.position = enu(s['home'][0], s['home'][1], 0.25)
            home.scale.x = home.scale.y = 6.0
            home.scale.z = 0.5
        else:
            home.action = Marker.DELETE
        arr.markers.append(home)

        # Mission: spheres + connecting line, current target highlighted
        wps = s.get('waypoints') or []
        line = self.marker('map', 'mission_line', 0, Marker.LINE_STRIP, rgba(0.3, 0.6, 1.0, 0.8))
        line.scale.x = 0.6
        for i, (n, e, a) in enumerate(wps):
            cur = i == s.get('wp_index') and s.get('mode') == 'AUTO'
            sp = self.marker('map', 'waypoints', i, Marker.SPHERE,
                             rgba(1.0, 0.9, 0.1) if cur else rgba(0.3, 0.6, 1.0))
            sp.pose.position = enu(n, e, a)
            sp.scale.x = sp.scale.y = sp.scale.z = 6.0 if cur else 4.0
            arr.markers.append(sp)
            line.points.append(enu(n, e, a))
            txt = self.marker('map', 'waypoint_labels', i, Marker.TEXT_VIEW_FACING, rgba(1, 1, 1))
            txt.pose.position = enu(n, e, a + 6)
            txt.scale.z = 5.0
            txt.text = f'WP{i + 1}'
            arr.markers.append(txt)
        for i in range(len(wps), 10):  # remove stale waypoints after a mission change
            for ns in ('waypoints', 'waypoint_labels'):
                d = self.marker('map', ns, i, Marker.SPHERE, rgba(0, 0, 0))
                d.action = Marker.DELETE
                arr.markers.append(d)
        if len(line.points) < 2:
            line.action = Marker.DELETE
        arr.markers.append(line)

        # Loiter / RTL circle at the target altitude of the aircraft's estimate
        circ = self.marker('map', 'circle', 0, Marker.LINE_STRIP, rgba(0.9, 0.3, 0.9, 0.9))
        circ.scale.x = 0.5
        if s.get('circle'):
            cn, ce, rad = s['circle']
            z = val(s, 'est_alt', s['alt'])
            for k in range(73):
                a = 2 * math.pi * k / 72
                circ.points.append(enu(cn + rad * math.cos(a), ce + rad * math.sin(a), z))
        else:
            circ.action = Marker.DELETE
        arr.markers.append(circ)

        # Wind arrow above the aircraft (length = 2 m per m/s)
        wind = self.marker('map', 'wind', 0, Marker.ARROW, rgba(0.2, 0.9, 0.9, 0.9))
        wn, we = val(s, 'wind_n'), val(s, 'wind_e')
        base = enu(s['n'], s['e'], s['alt'] + 12)
        wind.points = [base, Point(x=base.x + 2 * we, y=base.y + 2 * wn, z=base.z)]
        wind.scale.x, wind.scale.y, wind.scale.z = 0.5, 1.2, 1.5
        if math.hypot(wn, we) < 0.2:
            wind.action = Marker.DELETE
        arr.markers.append(wind)

        # Vertical drop line to the ground (height cue)
        drop = self.marker('map', 'drop', 0, Marker.LINE_LIST, rgba(0.8, 0.8, 0.8, 0.35))
        drop.scale.x = 0.15
        drop.points = [enu(s['n'], s['e'], s['alt']), enu(s['n'], s['e'], 0)]
        arr.markers.append(drop)

        # HUD text
        hud = self.marker(TRUTH, 'hud', 0, Marker.TEXT_VIEW_FACING,
                          rgba(1.0, 0.3, 0.3) if s.get('crashed') else rgba(1, 1, 1))
        hud.frame_locked = True
        hud.pose.position.z = 4.0 * self.scale
        hud.scale.z = 0.5 * self.scale
        err = lambda a, b: (a - b + 180) % 360 - 180  # noqa: E731
        hud.text = ('{mode}{arm}{crash}  t={t:.1f}s\n'
                    'alt {alt:.1f} m (est {ealt:.1f})  as {as_:.1f} m/s  thr {thr:.0%}\n'
                    'att err  roll {er:+.1f}  pitch {ep:+.1f}  yaw {ey:+.1f} deg').format(
            mode=s['mode'], arm=' ARMED' if s['armed'] else ' disarmed',
            crash='  CRASHED' if s.get('crashed') else '', t=s['t'], alt=s['alt'],
            ealt=val(s, 'est_alt'), as_=val(s, 'airspeed'), thr=val(s, 'throttle'),
            er=err(s['est_roll'], s['roll']), ep=err(s['est_pitch'], s['pitch']), ey=err(s['est_yaw'], s['yaw']))
        arr.markers.append(hud)

        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
