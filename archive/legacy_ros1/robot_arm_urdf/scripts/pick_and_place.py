#!/usr/bin/env python3
import sys, rospy, moveit_commander
from geometry_msgs.msg import Point

class Picker:
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node('picker_node')
        self.arm = moveit_commander.MoveGroupCommander("arm_group")
        self.arm.set_planning_time(10.0)
        self.arm.set_goal_tolerance(0.02)

        self.gripper = moveit_commander.MoveGroupCommander("gripper_group")
        self.executing = False

        # Subscribe ke koordinat dari kamera
        rospy.Subscriber('/target_coordinates', Point, self.callback)
        rospy.loginfo("Picker Node Siap. Menunggu koordinat dari kamera...")

    # Window jangkauan reachable di tinggi grasp (z~1.05). Dari peta IK: x=0.30..0.70 full 50/50.
    X_MIN = 0.30
    X_MAX = 0.70

    def callback(self, data):
        if self.executing:
            return
        if data.x < self.X_MIN:
            rospy.logwarn_throttle(5, f"Kotak kedeketan ke base (X={data.x:.2f} < {self.X_MIN}). Geser menjauh!")
            return
        if data.x > self.X_MAX:
            rospy.logwarn_throttle(5, f"Kotak di luar jangkauan (X={data.x:.2f} > {self.X_MAX}). Geser mendekat!")
            return

        self.executing = True
        x, y = data.x, data.y
        z_grasp    = data.z
        z_pregrasp = z_grasp + 0.10   # tetap di band reachable (z~1.15)
        z_lift     = z_grasp + 0.15   # z~1.20, masih 50/50 di peta IK

        # Buka gripper sebelum approach
        self.gripper.set_named_target("buka")
        self.gripper.go(wait=True)

        # Pre-grasp: 12cm di atas kotak
        self.arm.set_position_target([x, y, z_pregrasp])
        self.arm.set_goal_tolerance(0.05)
        self.arm.go(wait=True)
        self.arm.stop()
        self.arm.clear_pose_targets()

        # Turun ke posisi grasp
        self.arm.set_position_target([x, y, z_grasp])
        self.arm.set_goal_tolerance(0.05)
        success = self.arm.go(wait=True)
        self.arm.stop()
        self.arm.clear_pose_targets()

        if not success:
            rospy.logerr("Planning gagal. Cek RViz untuk visualisasi.")
            self.executing = False
            return

        # Tutup gripper (pick)
        self.gripper.set_named_target("tutup")
        self.gripper.go(wait=True)
        rospy.loginfo("SIIIIP! Kotak berhasil dipegang!")

        # Angkat objek
        self.arm.set_position_target([x, y, z_lift])
        self.arm.go(wait=True)
        self.arm.stop()
        self.arm.clear_pose_targets()

        # Kembali ke home dan lepas objek
        self.arm.set_named_target("home")
        self.arm.go(wait=True)
        self.gripper.set_named_target("buka")
        self.gripper.go(wait=True)
        rospy.loginfo("Objek dilepas di posisi home.")
        self.executing = False
            
if __name__ == '__main__':
    p = Picker()
    rospy.spin()