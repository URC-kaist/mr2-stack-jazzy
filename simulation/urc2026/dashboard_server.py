"""Serve the training build with a same-origin, read-only Gateway manifest."""

import argparse
import http.client
import json
import math
import threading
import time
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

ARM_NAMES = tuple(f"arm_j{i}" for i in range(1, 7)) + ("arm_gripper",)


MODERN_NAMES = tuple(f"J{i}" for i in range(1, 7)) + (
    "left_jaw_slide",
    "right_jaw_slide",
)


def arm_sample(names, positions, required=ARM_NAMES):
    # Ignore separate rocker messages and never combine different measurement times.
    if len(names) != len(positions) or len(set(names)) != len(names):
        return None
    values = dict(zip(names, positions))
    if all(math.isfinite(values.get(n, math.nan)) for n in required):
        return {n: values[n] for n in required}
    return None


def subscribe_rtf(server):
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.transport13 import Node

    def receive(msg):
        rate = msg.real_time_factor
        if not math.isfinite(rate) or rate < 0:
            rate = None
        server.rtf = (time.monotonic(), {"rtf": rate, "paused": msg.paused})

    node = Node()
    node.subscribe(WorldStatistics, "/world/empty_world/stats", receive)
    return node


def serve_arm(server):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    def receive(msg):
        if server.modern:
            data = arm_sample(msg.name, msg.position, MODERN_NAMES)
            if data:
                # Pad shoulders at zero travel: 34.4 mm apart minus two 10.5 mm pads.
                gap = 0.0134 + data["left_jaw_slide"] + data["right_jaw_slide"]
                sample = {f"arm_j{i}": data[f"J{i}"] for i in range(1, 7)}
                sample.update(gripper_gap_m=gap, control=server.control)
                server.arm = (time.monotonic(), sample)
            return
        sample = arm_sample(msg.name, msg.position)
        if sample is not None:
            # The arm encoder reports radians. The viewer needs the distance between pads.
            fraction = min(
                1.0, max(0.0, sample.pop("arm_gripper") / server.drive_limit)
            )
            sample["gripper_gap_m"] = 2 * fraction * server.jaw_travel
            sample["jaw_travel_m"] = server.jaw_travel
            server.arm = (time.monotonic(), sample)

    rclpy.init(args=[])
    node = rclpy.create_node("training_arm_viewer")
    node.create_subscription(
        JointState, "/joint_states", receive, qos_profile_sensor_data
    )
    if server.modern:
        from std_msgs.msg import String

        server.control = "Waiting"
        node.create_subscription(
            String, "/arm_2027/status", lambda s: setattr(server, "control", s.data), 1
        )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


class Dashboard(SimpleHTTPRequestHandler):
    def stream_samples(self, latest, interval):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.connection.settimeout(3)
        sent = 0.0
        try:
            while True:
                stamp, sample = latest()
                if stamp != sent and time.monotonic() - stamp < max(0.5, 2 * interval):
                    self.wfile.write(f"data: {json.dumps(sample)}\n\n".encode())
                    sent = stamp
                else:
                    # Detect closed tabs without replaying stale samples.
                    self.wfile.write(b": idle\n\n")
                time.sleep(interval)
        except (ConnectionError, TimeoutError):
            return

    def lite_stats(self):
        from lite_feedback import read_stats
        return read_stats(self.server.lite_stats)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path.rstrip("/") == "/vr":
            self.path = "/index.html"
            return super().do_GET()
        if path == "/internal/control-feedback":
            if not self.server.lite_stats:
                return self.send_error(404)
            sample = self.lite_stats()
            sample.pop("rtf")
            data = json.dumps(sample).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/training/rtf":
            if self.server.lite_stats:
                def latest():
                    stats = self.lite_stats()
                    return time.monotonic(), {"rtf": stats["rtf"], "paused": stats["paused"]}
                return self.stream_samples(latest, 0.5)
            return self.stream_samples(lambda: self.server.rtf, 0.5)
        if path == "/training/arm":
            if not self.server.arm_enabled:
                return self.send_error(404)
            return self.stream_samples(lambda: self.server.arm, 0.1)
        if path != "/video/streams":
            return super().do_GET()
        conn = http.client.HTTPConnection(
            "127.0.0.1", self.server.gateway_port, timeout=2
        )
        try:
            conn.request("GET", "/video/streams")
            response = conn.getresponse()
            data = response.read()
        except (OSError, http.client.HTTPException):
            self.send_error(502, "Gateway unavailable")
            return
        finally:
            conn.close()
        self.send_response(response.status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("port", type=int)
    parser.add_argument("gateway", type=int)
    parser.add_argument("directory")
    parser.add_argument("--gazebo-stats", action="store_true")
    parser.add_argument("--lite-stats")
    arm = parser.add_mutually_exclusive_group()
    arm.add_argument("--arm", type=float, nargs=2, metavar=("DRIVE_LIMIT", "JAW_TRAVEL"))
    arm.add_argument("--arm-2027", action="store_true")
    args = parser.parse_args()
    with ThreadingHTTPServer(
        ("127.0.0.1", args.port), partial(Dashboard, directory=args.directory)
    ) as server:
        server.lite_stats = args.lite_stats
        server.gateway_port = args.gateway
        server.modern = args.arm_2027
        server.arm_enabled = server.modern or args.arm is not None
        if args.arm:
            server.drive_limit, server.jaw_travel = args.arm
        server.arm = (0.0, None)
        server.rtf = (0.0, None)
        # Radio-only sessions have no simulation clock or Gazebo dependency.
        if args.gazebo_stats:
            stats_node = subscribe_rtf(server)
        try:
            if server.arm_enabled:
                serve_arm(server)
            else:
                server.serve_forever()
        except KeyboardInterrupt:
            pass
