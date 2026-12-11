#!/usr/bin/env python3
import json
import math
import random
import subprocess

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

WORLD_NAME = "tabletop_world"
CUBE_NAMES = ("red_cube", "green_cube", "blue_cube")

# posisi nominal di atas meja (permukaan meja z = 0.75 m, tinggi kubus 0.045 m)
DEFAULT_POSES = {
    "red_cube": (0.40, -0.16, 0.774, 0.0),
    "green_cube": (0.48, -0.02, 0.774, 0.0),
    "blue_cube": (0.36, 0.10, 0.774, 0.0),
}

# batas area spawn acak yang seluruhnya aman dalam jangkauan top-down SE(3) UR5e
SPAWN_X_RANGE = (0.30, 0.54)
SPAWN_Y_RANGE = (-0.26, 0.14)
SPAWN_Z = 0.774
MIN_CUBE_SPACING = 0.105


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class SceneResetNode(Node):
    def __init__(self):
        super().__init__("scene_reset_node")
        self.cube_poses = {}
        self.initial_reset_done = False

        self.pose_pub = self.create_publisher(String, "/scene/cube_poses", 10)
        self.create_subscription(TFMessage, "/scene/gz_poses", self._on_gz_poses, 10)
        # tunggu /joint_states muncul dulu (tanda robot + workbench sudah ter-spawn) lalu rapikan kubus
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)

        self.create_service(Trigger, "/scene/reset_cubes", self._handle_reset)
        self.create_service(Trigger, "/scene/randomize_cubes", self._handle_randomize)

        self.create_timer(0.1, self._publish_cube_poses)
        self.get_logger().info("scene_reset_node siap (service /scene/reset_cubes & /scene/randomize_cubes)")

    def _on_joint_states(self, _msg: JointState):
        if self.initial_reset_done:
            return
        self.initial_reset_done = True
        self.get_logger().info("robot & workbench terdeteksi, menempatkan ulang kubus ke atas meja")
        self._apply_poses(DEFAULT_POSES)

    def _on_gz_poses(self, msg: TFMessage):
        for tf in msg.transforms:
            name = tf.child_frame_id
            if name in CUBE_NAMES:
                t = tf.transform.translation
                q = tf.transform.rotation
                self.cube_poses[name] = {
                    "x": round(t.x, 4),
                    "y": round(t.y, 4),
                    "z": round(t.z, 4),
                    "yaw": round(quat_to_yaw(q.x, q.y, q.z, q.w), 4),
                }

    def _publish_cube_poses(self):
        if not self.cube_poses:
            return
        msg = String()
        msg.data = json.dumps(self.cube_poses)
        self.pose_pub.publish(msg)

    def _set_entity_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> bool:
        # pakai ign service set_pose langsung biar konsisten lintas versi ros_gz_bridge Humble
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        req = (
            f'name: "{name}" '
            f'position {{ x: {x:.4f} y: {y:.4f} z: {z:.4f} }} '
            f'orientation {{ x: 0.0 y: 0.0 z: {qz:.5f} w: {qw:.5f} }}'
        )
        cmd = [
            "ign", "service",
            "-s", f"/world/{WORLD_NAME}/set_pose",
            "--reqtype", "ignition.msgs.Pose",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", "2000",
            "--req", req,
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        ok = res.returncode == 0 and "true" in res.stdout.lower()
        if not ok:
            self.get_logger().warn(f"gagal set_pose {name}: {res.stdout.strip()} {res.stderr.strip()}")
        return ok

    def _apply_poses(self, poses: dict) -> bool:
        all_ok = True
        for name, (x, y, z, yaw) in poses.items():
            if not self._set_entity_pose(name, x, y, z, yaw):
                all_ok = False
        return all_ok

    def _sample_collision_free_poses(self) -> dict:
        # rejection sampling sederhana supaya jarak antar kubus selalu aman untuk clearance jari 85 mm
        chosen = []
        poses = {}
        for name in CUBE_NAMES:
            for _ in range(200):
                x = random.uniform(*SPAWN_X_RANGE)
                y = random.uniform(*SPAWN_Y_RANGE)
                if all(math.hypot(x - px, y - py) >= MIN_CUBE_SPACING for px, py in chosen):
                    yaw = random.uniform(-math.pi / 4.0, math.pi / 4.0)
                    chosen.append((x, y))
                    poses[name] = (x, y, SPAWN_Z, yaw)
                    break
            else:
                poses[name] = DEFAULT_POSES[name]
        return poses

    def _handle_reset(self, _req, res):
        ok = self._apply_poses(DEFAULT_POSES)
        res.success = ok
        res.message = "kubus dikembalikan ke posisi awal" if ok else "sebagian kubus gagal di-reset"
        return res

    def _handle_randomize(self, _req, res):
        poses = self._sample_collision_free_poses()
        ok = self._apply_poses(poses)
        res.success = ok
        res.message = json.dumps({k: [round(v, 3) for v in val] for k, val in poses.items()})
        return res


def main():
    rclpy.init()
    node = SceneResetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
