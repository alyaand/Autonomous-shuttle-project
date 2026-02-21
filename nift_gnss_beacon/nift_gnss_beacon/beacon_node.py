import os
import queue
from pathlib import Path
from datetime import datetime, timezone

import socketio
from dotenv import load_dotenv

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import NavSatFix, NavSatStatus
from geometry_msgs.msg import TwistStamped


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
        self.filter_id = os.getenv("MCITY_BEACON_ID", "")  # optional

        if not self.api_key:
            raise RuntimeError("MCITY_OCTANE_KEY not set. Create .env based on .env.example")

        # Publishers
        self.pub_fix = self.create_publisher(NavSatFix, "/gnss/fix", qos_profile_sensor_data)
        self.pub_vel = self.create_publisher(TwistStamped, "/gnss/vel", qos_profile_sensor_data)

        # Thread-safe queue for incoming normalized data
        self.q = queue.Queue(maxsize=200)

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

    def _handle_payload(self, payload: dict):
        n = normalize(payload)
        if self.filter_id and n.get("id") and n["id"] != self.filter_id:
            return
        try:
            self.q.put_nowait(n)
        except queue.Full:
            # drop oldest by removing one then inserting new
            try:
                _ = self.q.get_nowait()
                self.q.put_nowait(n)
            except Exception:
                pass

    def _publish_latest(self):
        latest = None
        while True:
            try:
                latest = self.q.get_nowait()
            except queue.Empty:
                break

        if latest is None:
            return

        lat = latest.get("lat")
        lon = latest.get("lon")
        if lat is None or lon is None:
            return

        # NavSatFix
        fix = NavSatFix()
        fix.header.stamp = iso8601_to_ros_time(self, latest.get("ts"))
        fix.header.frame_id = "gnss_link"   # Match the frame in tf2

        fix.latitude = float(lat)
        fix.longitude = float(lon)

        # altitude：你 payload 有 elevation（相對海平面）與 altitude(可能 0)，先用 elevation 優先
        elev = latest.get("elev")
        fix.altitude = float(elev) if elev is not None else float(latest.get("alt", 0.0))

        fix.status.status = NavSatStatus.STATUS_FIX  # 先保守當作有 fix
        fix.status.service = NavSatStatus.SERVICE_GPS

        # covariance unknown
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        self.pub_fix.publish(fix)

        # speed -> TwistStamped (m/s)
        spd = latest.get("speed")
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
