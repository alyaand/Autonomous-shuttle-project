import os
from pathlib import Path
from datetime import datetime, timezone
import math
import threading
from std_msgs.msg import Float64
import socketio
from dotenv import load_dotenv

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import NavSatFix, NavSatStatus
from geometry_msgs.msg import TwistStamped

# --- DIAGNOSTICS SETUP ---
import diagnostic_updater
import diagnostic_msgs.msg


def iso8601_to_ros_time(node: Node, s: str):
    """
    Convert ISO8601 like '2026-01-30T19:37:12.593+00:00' to ROS time.
    If parsing fails, fallback to node clock now().
    """
    if not s:
        return node.get_clock().now().to_msg()
    try:
        dt = datetime.fromisoformat(s)
        if dt.tzinfo is None:
            dt = dt.replace(tzinfo=timezone.utc)
        ts = dt.timestamp()
        sec = int(ts)
        nanosec = int((ts - sec) * 1e9)
        msg = rclpy.time.Time(seconds=sec, nanoseconds=nanosec).to_msg()
        return msg
    except Exception:
        return node.get_clock().now().to_msg()


def normalize(payload: dict) -> dict:
    """
    Normalize two observed schemas into one dict.
    Returns keys: id, ts, lat, lon, alt, speed, heading
    """
    # ID
    beacon_id = payload.get("id") or payload.get("idFixed") or payload.get("idTemporary")

    # Schema A: state.dynamics
    if isinstance(payload.get("state"), dict) and isinstance(payload["state"].get("dynamics"), dict):
        dyn = payload["state"]["dynamics"]
        return {
            "id": beacon_id,
            "ts": dyn.get("updated") or payload.get("updated"),
            "lat": dyn.get("latitude"),
            "lon": dyn.get("longitude"),
            "alt": dyn.get("altitude", 0.0),
            "elev": dyn.get("elevation"),
            "speed": dyn.get("velocity"),
            "heading": dyn.get("heading"),
            "source": "state_dynamics",
        }

    # Schema B: flat J2735
    return {
        "id": beacon_id,
        "ts": payload.get("updated"),
        "lat": payload.get("latitude"),
        "lon": payload.get("longitude"),
        "alt": 0.0,
        "elev": payload.get("elevation"),
        "speed": payload.get("speed"),
        "heading": payload.get("heading"),
        "source": "j2735_bsm",
    }

def compute_heading_from_beacons(lat_r, lon_r, lat_f, lon_f):
    """
    rear -> front 計算 heading
    0 deg = 北
    90 deg = 東
    """
    R = 6371000.0

    lat_r_rad = math.radians(lat_r)
    lon_r_rad = math.radians(lon_r)
    lat_f_rad = math.radians(lat_f)
    lon_f_rad = math.radians(lon_f)

    lat_avg = 0.5 * (lat_r_rad + lat_f_rad)

    dx = (lon_f_rad - lon_r_rad) * math.cos(lat_avg) * R
    dy = (lat_f_rad - lat_r_rad) * R

    heading_rad = math.atan2(dx, dy)
    heading_deg = math.degrees(heading_rad)

    if heading_deg < 0:
        heading_deg += 360.0

    return heading_rad, heading_deg



class BeaconNode(Node):
    def __init__(self):
        super().__init__("nift_beacon_node")

        # Load .env from workspace root if present, else current directory.
        # You will create .env locally (not committed) based on .env.example.
        # For robustness, search upward from this file.
        env_path = Path(__file__).resolve()
        for parent in [env_path.parent, *env_path.parents]:
            candidate = parent / ".env"
            if candidate.exists():
                load_dotenv(candidate)
                break
        else:
            load_dotenv()

        self.api_key = os.getenv("MCITY_OCTANE_KEY")
        self.server = os.getenv("MCITY_OCTANE_SERVER", "https://octane.um.city")
        self.namespace = os.getenv("MCITY_OCTANE_NAMESPACE", "/octane")
        self.filter_id_front = os.getenv("MCITY_FRONT_BEACON_ID", "")
        self.filter_id_rear = os.getenv("MCITY_REAR_BEACON_ID", "")
        self.data_lock = threading.Lock()
        self.latest_by_id = {}
        
        
        if not self.api_key:
            raise RuntimeError("MCITY_OCTANE_KEY not set. Create .env based on .env.example")


        # Publishers
        self.pub_fix = self.create_publisher(NavSatFix, "/gnss/fix", qos_profile_sensor_data)
        self.pub_vel = self.create_publisher(TwistStamped, "/gnss/vel", qos_profile_sensor_data)
        self.pub_heading = self.create_publisher(Float64, "/gnss/heading_deg", qos_profile_sensor_data)


        # Data storage (remove queue)
        
        # Socket.IO client
        self.sio = socketio.Client(reconnection=True, reconnection_attempts=0, reconnection_delay=1)

        @self.sio.on("connect", namespace=self.namespace)
        def _on_connect():
            self.get_logger().info("socket connected, sending auth")
            self.sio.emit("auth", {"x-api-key": self.api_key}, namespace=self.namespace)

        @self.sio.on("auth_ok", namespace=self.namespace)
        def _on_auth_ok(_data):
            self.get_logger().info("auth_ok, joining channels beacon + v2x_obu_parsed")
            self.sio.emit("join", {"channel": "beacon"}, namespace=self.namespace)
            self.sio.emit("join", {"channel": "v2x_obu_parsed"}, namespace=self.namespace)

        @self.sio.on("beacon_update", namespace=self.namespace)
        def _on_beacon_update(data):
            self._handle_payload(data)

        @self.sio.on("v2x_BSM", namespace=self.namespace)
        def _on_v2x_bsm(data):
            self._handle_payload(data)

        @self.sio.on("disconnect", namespace=self.namespace)
        def _on_disconnect():
            self.get_logger().warn("socket disconnected")

        # Start socket connection
        self.get_logger().info(f"connecting to {self.server} namespace={self.namespace}")
        self.sio.connect(self.server, namespaces=[self.namespace])

        # Timer to publish (50 Hz timer is fine; only publishes when data exists)
        self.timer = self.create_timer(0.02, self._publish_latest)

        # --- DIAGNOSTICS SETUP ---
        self.diag_updater = diagnostic_updater.Updater(self)
        self.diag_updater.setHardwareID("gnss_beacon")
        self.diag_updater.add("Octane Server Connection", self._diagnostics_callback)

    def _diagnostics_callback(self, stat):
        # Check if the Socket.io client is currently connected
        if hasattr(self, 'sio') and self.sio.connected:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Connected to RTK Server")
        else:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.ERROR, "DISCONNECTED from Server")
        return stat

    # def _handle_payload(self, payload: dict):
    #     n = normalize(payload)
    #     if self.filter_id and n.get("id") and n["id"] != self.filter_id:
    #         return
    #     try:
    #         self.q.put_nowait(n)
    #     except queue.Full:
    #         # drop oldest by removing one then inserting new
    #         try:
    #             _ = self.q.get_nowait()
    #             self.q.put_nowait(n)
    #         except Exception:
    #             pass
    def _handle_payload(self, payload: dict):
        n = normalize(payload)
        beacon_id = n.get("id")
        if beacon_id is None:
            return

        if beacon_id not in [self.filter_id_front, self.filter_id_rear]:
            return

        with self.data_lock:
            self.latest_by_id[beacon_id] = n

    def _publish_latest(self):
        with self.data_lock:
            front = self.latest_by_id.get(self.filter_id_front)
            rear = self.latest_by_id.get(self.filter_id_rear)

        if front is None or rear is None:
            return

        lat_f = front.get("lat")
        lon_f = front.get("lon")
        lat_r = rear.get("lat")
        lon_r = rear.get("lon")

        if lat_f is None or lon_f is None or lat_r is None or lon_r is None:
            return

        # 1. fix：位置只用 front beacon
        fix = NavSatFix()
        fix.header.stamp = iso8601_to_ros_time(self, front.get("ts"))
        fix.header.frame_id = "gps"

        fix.latitude = float(lat_f)
        fix.longitude = float(lon_f)

        elev_f = front.get("elev")
        fix.altitude = float(elev_f) if elev_f is not None else float(front.get("alt", 0.0))

        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        self.pub_fix.publish(fix)

        # 2. heading：rear -> front
        _, heading_deg = compute_heading_from_beacons(
            float(lat_r), float(lon_r),
            float(lat_f), float(lon_f)
        )

        heading_msg = Float64()
        heading_msg.data = heading_deg
        self.pub_heading.publish(heading_msg)

        # 3. vel：保留，用 front beacon 的 speed
        spd = front.get("speed")
        if spd is not None:
            tw = TwistStamped()
            tw.header = fix.header
            tw.twist.linear.x = float(spd)
            self.pub_vel.publish(tw)


def main():
    rclpy.init()
    node = BeaconNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.sio.disconnect()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
