"""Offline RM27 synthetic clouds. Run only with the isolated test launcher."""

import math
import time
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_numpy
from terrain_analyzer.msg import TunnelStatus
from tf2_ros import TransformBroadcaster

rclpy.init()
node = rclpy.create_node("terrain_probe")
pub = node.create_publisher(PointCloud2, "/probe_cloud", 10)
tf = TransformBroadcaster(node)
statuses, clouds = [], []
node.create_subscription(TunnelStatus, "/tunnel_status", statuses.append, 10)
node.create_subscription(PointCloud2, "/terrain_filtered_points", clouds.append, 10)


def spin(duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


def run(a, x=0.0, k=1, angle=0.0, offset=0.0, yaw=0.0):
    t = TransformStamped()
    t.header.frame_id = "odom"
    t.child_frame_id = "base_link"
    t.transform.rotation.w = math.cos((angle + yaw) / 2)
    t.transform.rotation.z = math.sin((angle + yaw) / 2)
    t.transform.translation.x = float(x * math.cos(angle) - offset * math.sin(angle))
    t.transform.translation.y = float(x * math.sin(angle) + offset * math.cos(angle))
    rotation = np.array(
        [
            [math.cos(angle), math.sin(angle), 0],
            [-math.sin(angle), math.cos(angle), 0],
            [0, 0, 1],
        ]
    )
    for _ in range(k):
        statuses.clear()
        clouds.clear()
        t.header.stamp = node.get_clock().now().to_msg()
        tf.sendTransform(t)
        spin(0.02)
        pub.publish(create_cloud_xyz32(t.header, a @ rotation))
        end = time.monotonic() + 3
        while (not statuses or not clouds) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert statuses and clouds, "node did not respond"
        m = statuses[-1]
        q = (
            read_points_numpy(clouds[-1]) @ rotation.T
            if clouds[-1].width
            else np.empty((0, 3))
        )
    print(
        f"x={x:.2f} n={k} kept={len(q)} detected={m.tunnel_detected} "
        f"d={m.entry_distance:.3f} fold={m.can_turn} exit={m.tunnel_exited}",
        flush=True,
    )
    return m, q


spin(1)
u = np.random.default_rng(42).uniform
X = u(0, 2, 8000)
Y = u(-0.48, 0.48, len(X))
floor = np.c_[X, Y, 0 * X]
for degrees in (11, 12, 14, 15, 20, 23, 46, -46, 55):
    print("slope", degrees)
    gradient = np.tan(np.deg2rad(degrees))
    ramp = np.c_[X, Y, (X - 1) * gradient]
    m, q = run(ramp)
    if degrees == 55:
        assert len(q) > 0.98 * len(X)
    else:
        assert len(q) < 0.02 * len(X)
        # Simulated object 140 mm above the local surface, with 2 mm noise.
        noisy = ramp.copy()
        noisy[:, 2] += u(-0.002, 0.002, len(X))
        obj = noisy[:120].copy()
        obj[:, 2] += 0.14
        m, q = run(np.vstack([noisy, obj]))
        assert sum(q[:, 2] - (q[:, 0] - 1) * gradient > 0.12) == len(obj)
        assert len(q) < len(obj) + 0.02 * len(X)
wall = np.c_[np.full(len(X), 1.25), Y, X]
m, q = run(wall)
assert len(q) == len(wall)
roof = np.c_[u(1, 1.35, 900), u(-0.395, 0.395, 900), np.full(900, 0.27)]
walls = [
    np.c_[u(0.9, 1.45, 350), np.full(350, sign * 0.4), u(0.035, 0.245, 350)]
    for sign in [-1, 1]
]
obstacle = np.c_[u(1.1, 1.2, 60), u(-0.05, 0.05, 60), np.full(60, 0.14)]
full = np.vstack([floor, roof, *walls, obstacle])
for scene in [
    np.vstack([floor, roof]),
    np.vstack([floor, roof, walls[0]]),
    floor + [0, 0, 0.25],
]:
    m, q = run(scene, k=5)
    assert not m.tunnel_detected and (q[:, 2] > 0.24).sum() >= 900
# Diagonal span of a 580 mm square exceeds 800 mm.
m, q = run(full, k=5, yaw=math.pi / 4)
assert not m.tunnel_detected and sum(q[:, 2] > 0.255) == 900
m, q = run(full, k=5, offset=0.2)
assert not m.can_turn and not m.tunnel_detected
run(floor, -0.1)
m, q = run(full, k=4)
assert not m.tunnel_detected
m, q = run(full)
assert m.tunnel_detected and not m.can_turn and abs(m.entry_distance - 0.71) < 0.01
assert sum(q[:, 2] > 0.255) < 20 and sum(np.isclose(q[:, 2], 0.14)) >= 60
assert sum(np.abs(q[:, 1]) > 0.399) > 600
m, q = run(full, 0.30)
assert not m.can_turn
m, q = run(full, 0.32)
assert m.can_turn
m, q = run(np.vstack([floor, roof, obstacle]), 1.2, 3)
assert m.can_turn and sum(q[:, 2] > 0.255) < 20 and sum(np.isclose(q[:, 2], 0.14)) >= 60
# Long occlusions must not release the head or suppress unverified obstacles.
m, q = run(np.vstack([floor, roof, obstacle]), 1.2, 7)
assert m.can_turn and not m.tunnel_exited and sum(q[:, 2] > 0.255) == 900
m, q = run(floor, 1.93, 5)
assert m.can_turn and not m.tunnel_exited
m, q = run(floor, 1.96, 4)
assert m.can_turn and not m.tunnel_exited
m, q = run(floor, 1.96)
assert not m.can_turn and m.tunnel_exited
# A visible tunnel behind the robot must not be re-armed while driving away.
m, q = run(full, 2.1, 5)
assert m.tunnel_exited and not m.can_turn
# Approach the same plate in reverse. Its far edge is now the entry.
m, q = run(full, 2.02, 5)
assert m.can_turn and abs(m.entry_distance - 0.38) < 0.01
m, q = run(floor, 0.35, 5)
assert m.tunnel_exited and not m.can_turn
for i, deg in enumerate([30, 53, 90, 117, 145, 180, 220, 277, 330]):
    print("heading", deg)
    alt = full.copy()
    alt[8000:8900, 2] = [0.25, 0.26, 0.27][i % 3]
    alt += u(-0.003, 0.003, alt.shape)
    angle = np.deg2rad(deg)
    run(floor, 0.0, 1, angle)
    m, q = run(alt, 0.32, 5, angle)
    assert m.can_turn and m.tunnel_detected
    assert sum((q[:, 2] > 0.245) & (np.abs(q[:, 1]) < 0.37)) < 10
    m, q = run(floor, 2.1, 5, angle)
    assert m.tunnel_exited and not m.can_turn
print("PASS")
node.destroy_node()
rclpy.shutdown()
