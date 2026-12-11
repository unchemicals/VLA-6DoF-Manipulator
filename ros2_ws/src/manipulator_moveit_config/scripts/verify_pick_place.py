#!/usr/bin/env python3
import argparse
import json
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
    PositionIKRequest,
)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
READY_JOINTS = (0.0, -1.75, 1.65, -1.47, -1.5708, 0.0)

GRIPPER_OPEN = 0.0425
# kubus 45 mm (setengah = 22.5 mm); target 20.5 mm memberi squeeze 1.5 mm per sisi pada DART
GRIPPER_GRASP = 0.0205

TRAY_CENTER = (0.38, 0.34)
TRAY_HALF_SIZE = 0.095
# slot drop berbeda per warna biar 3 kubus tidak saling menumpuk di dalam tray
TRAY_OFFSETS = {
    "red_cube": (-0.045, -0.040),
    "green_cube": (0.045, -0.040),
    "blue_cube": (0.0, 0.045),
}


def make_top_down_pose(x: float, y: float, z: float, yaw: float = 0.0) -> Pose:
    # q = q_z(yaw) * q_x(pi) -> +Z tcp_link lurus ke bawah (-Z world) dan jari sejajar yaw kubus
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation.x = math.cos(yaw * 0.5)
    pose.orientation.y = math.sin(yaw * 0.5)
    pose.orientation.z = 0.0
    pose.orientation.w = 0.0
    return pose


class PickPlaceVerifier(Node):
    def __init__(self):
        super().__init__("pick_place_verifier")
        self.cube_poses = {}
        self.create_subscription(String, "/scene/cube_poses", self._on_poses, 10)

        self.move_group_ac = ActionClient(self, MoveGroup, "/move_action")
        self.exec_traj_ac = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.gripper_ac = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

        self.cartesian_cli = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")
        self.randomize_cli = self.create_client(Trigger, "/scene/randomize_cubes")
        self.reset_cli = self.create_client(Trigger, "/scene/reset_cubes")

    def _on_poses(self, msg: String):
        try:
            self.cube_poses = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def spin_wait(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self) -> bool:
        self.get_logger().info("menunggu action server MoveIt 2, gripper, dan service scene...")
        for name, client in [
            ("move_action", self.move_group_ac),
            ("execute_trajectory", self.exec_traj_ac),
            ("gripper_controller", self.gripper_ac),
        ]:
            if not client.wait_for_server(timeout_sec=20.0):
                self.get_logger().error(f"action server {name} tidak merespons")
                return False

        for name, client in [
            ("compute_cartesian_path", self.cartesian_cli),
            ("compute_ik", self.ik_cli),
            ("randomize_cubes", self.randomize_cli),
        ]:
            if not client.wait_for_service(timeout_sec=20.0):
                self.get_logger().error(f"service {name} tidak merespons")
                return False

        # tunggu data pose kubus masuk dari Gazebo
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and len(self.cube_poses) < 3:
            rclpy.spin_once(self, timeout_sec=0.1)
        return len(self.cube_poses) == 3

    def call_trigger(self, client) -> bool:
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            return False
        return future.result().success

    def move_gripper(self, width_per_finger: float, duration_sec: float = 0.8) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["gripper_left_finger_joint", "gripper_right_finger_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(width_per_finger), float(width_per_finger)]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        goal.trajectory.points = [pt]

        send_fut = self.gripper_ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
        handle = send_fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn("goal gripper ditolak")
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=duration_sec + 4.0)
        return res_fut.done()

    def move_to_joints(self, joint_values, vel_scale: float = 0.35, acc_scale: float = 0.30) -> bool:
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = vel_scale
        req.max_acceleration_scaling_factor = acc_scale

        constraints = Constraints()
        for name, val in zip(ARM_JOINTS, joint_values):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints = [constraints]

        return self._send_move_group(goal)

    def compute_ik(self, pose: Pose, seed_joints=READY_JOINTS):
        # hitung IK SE(3) dengan seed elbow-up agar cabang kinematika konsisten dan jauh dari singularitas
        req = GetPositionIK.Request()
        ik_req = PositionIKRequest()
        ik_req.group_name = "arm"
        ik_req.ik_link_name = "tcp_link"
        ik_req.avoid_collisions = True
        ik_req.timeout = Duration(sec=1, nanosec=0)

        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose = pose
        ik_req.pose_stamped = ps

        js = JointState()
        js.name = list(ARM_JOINTS)
        js.position = [float(v) for v in seed_joints]
        ik_req.robot_state.joint_state = js

        req.ik_request = ik_req
        fut = self.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        sol_map = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [sol_map[j] for j in ARM_JOINTS]

    def move_to_pose(self, pose: Pose, vel_scale: float = 0.35, acc_scale: float = 0.30) -> bool:
        # utamakan IK ber-seed elbow-up lalu plan joint-space supaya OMPL tidak memilih cabang siku terbalik
        ik_joints = self.compute_ik(pose, seed_joints=READY_JOINTS)
        if ik_joints is not None:
            for _ in range(2):
                if self.move_to_joints(ik_joints, vel_scale=vel_scale, acc_scale=acc_scale):
                    return True
                self.spin_wait(0.2)

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.num_planning_attempts = 8
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = vel_scale
        req.max_acceleration_scaling_factor = acc_scale

        # fallback ke pose constraint penuh SE(3) jika seed IK tidak menemukan solusi
        pos_c = PositionConstraint()
        pos_c.header.frame_id = "world"
        pos_c.link_name = "tcp_link"
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [0.004]
        bv = BoundingVolume()
        bv.primitives = [prim]
        bv.primitive_poses = [pose]
        pos_c.constraint_region = bv
        pos_c.weight = 1.0

        ori_c = OrientationConstraint()
        ori_c.header.frame_id = "world"
        ori_c.link_name = "tcp_link"
        ori_c.orientation = pose.orientation
        ori_c.absolute_x_axis_tolerance = 0.02
        ori_c.absolute_y_axis_tolerance = 0.02
        ori_c.absolute_z_axis_tolerance = 0.02
        ori_c.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints = [pos_c]
        constraints.orientation_constraints = [ori_c]
        req.goal_constraints = [constraints]

        return self._send_move_group(goal)

    def _send_move_group(self, goal: MoveGroup.Goal) -> bool:
        send_fut = self.move_group_ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=10.0)
        handle = send_fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn("goal MoveGroup ditolak")
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=30.0)
        if not res_fut.done() or res_fut.result() is None:
            self.get_logger().warn("timeout eksekusi MoveGroup")
            return False

        code = res_fut.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().warn(f"MoveGroup gagal dengan error_code={code}")
            return False
        return True

    def move_cartesian(self, waypoints, vel_scale: float = 0.25, acc_scale: float = 0.20) -> bool:
        # beri jeda singkat agar state joint stabil sebelum menghitung lintasan lurus
        self.spin_wait(0.15)
        req = GetCartesianPath.Request()
        req.header.frame_id = "world"
        req.group_name = "arm"
        req.link_name = "tcp_link"
        req.waypoints = waypoints
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True

        fut = self.cartesian_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        res = fut.result()
        if res is None or res.fraction < 0.95:
            frac = 0.0 if res is None else res.fraction
            self.get_logger().warn(f"cartesian path tidak penuh (fraction={frac:.2f})")
            return False

        # skala ulang timestamp trajectory dan pastikan strictly increasing agar lolos validasi MoveIt 2
        traj = res.solution
        scale = 1.0 / max(vel_scale, 0.05)
        prev_t = -1.0
        for idx, pt in enumerate(traj.joint_trajectory.points):
            t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) * scale
            if idx == 0:
                t = 0.0
            elif t <= prev_t + 0.01:
                t = prev_t + 0.02
            prev_t = t
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
            pt.velocities = [v / scale for v in pt.velocities]
            pt.accelerations = [a / (scale * scale) for a in pt.accelerations]

        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = traj
        send_fut = self.exec_traj_ac.send_goal_async(exec_goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=10.0)
        handle = send_fut.result()
        if handle is None or not handle.accepted:
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=25.0)
        if not res_fut.done() or res_fut.result() is None:
            return False
        return res_fut.result().result.error_code.val == MoveItErrorCodes.SUCCESS

    def pick_and_place(self, cube_name: str) -> bool:
        self.spin_wait(0.3)
        if cube_name not in self.cube_poses:
            self.get_logger().error(f"pose {cube_name} tidak ditemukan")
            return False

        p = self.cube_poses[cube_name]
        cx, cy, cz, cyaw = p["x"], p["y"], p["z"], p["yaw"]
        self.get_logger().info(f"target {cube_name} di ({cx:.3f}, {cy:.3f}, {cz:.3f}), yaw={cyaw:.2f}")

        pre_grasp = make_top_down_pose(cx, cy, cz + 0.13, cyaw)
        grasp = make_top_down_pose(cx, cy, cz + 0.002, cyaw)
        lift = make_top_down_pose(cx, cy, cz + 0.16, cyaw)

        dx, dy = TRAY_OFFSETS[cube_name]
        tx, ty = TRAY_CENTER[0] + dx, TRAY_CENTER[1] + dy
        pre_place = make_top_down_pose(tx, ty, 0.93, 0.0)
        place = make_top_down_pose(tx, ty, 0.805, 0.0)

        self.move_gripper(GRIPPER_OPEN, 0.6)
        if not self.move_to_pose(pre_grasp):
            return False
        if not self.move_cartesian([grasp], vel_scale=0.25):
            return False

        # jepit kubus dan tunggu 0.5 detik supaya gaya kontak DART stabil sebelum diangkat
        self.move_gripper(GRIPPER_GRASP, 0.7)
        self.spin_wait(0.5)

        if not self.move_cartesian([lift], vel_scale=0.22):
            return False

        self.spin_wait(0.3)
        lifted_z = self.cube_poses.get(cube_name, {}).get("z", 0.0)
        if lifted_z < 0.84:
            self.get_logger().warn(f"{cube_name} gagal terangkat (z={lifted_z:.3f})")
            self.move_gripper(GRIPPER_OPEN, 0.5)
            return False

        if not self.move_to_pose(pre_place, vel_scale=0.25, acc_scale=0.20):
            return False
        if not self.move_cartesian([place], vel_scale=0.22):
            return False

        self.move_gripper(GRIPPER_OPEN, 0.6)
        self.spin_wait(0.4)
        self.move_cartesian([pre_place], vel_scale=0.30)
        self.spin_wait(0.4)

        final_p = self.cube_poses.get(cube_name, {})
        fx, fy, fz = final_p.get("x", 0.0), final_p.get("y", 0.0), final_p.get("z", 0.0)
        in_tray = (
            abs(fx - TRAY_CENTER[0]) <= TRAY_HALF_SIZE
            and abs(fy - TRAY_CENTER[1]) <= TRAY_HALF_SIZE
            and 0.75 <= fz <= 0.83
        )
        self.get_logger().info(
            f"hasil {cube_name}: posisi akhir ({fx:.3f}, {fy:.3f}, {fz:.3f}) -> "
            f"{'SUKSES di dalam tray' if in_tray else 'GAGAL di luar tray'}"
        )
        return in_tray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=3, help="jumlah ronde randomisasi (3 kubus/ronde)")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = PickPlaceVerifier()
    if not node.wait_ready():
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    total = 0
    passed = 0
    for r in range(1, args.rounds + 1):
        node.get_logger().info(f"=== ronde {r}/{args.rounds}: mengacak posisi kubus ===")
        node.move_to_joints(READY_JOINTS)
        node.call_trigger(node.randomize_cli)
        node.spin_wait(0.8)

        for cube in ("red_cube", "green_cube", "blue_cube"):
            total += 1
            if node.pick_and_place(cube):
                passed += 1
        node.move_to_joints(READY_JOINTS)

    node.get_logger().info(f"ringkasan verifikasi Phase 2: {passed}/{total} sukses ({100.0 * passed / max(total, 1):.1f}%)")
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if passed == total else 1)


if __name__ == "__main__":
    main()
