#!/usr/bin/env python3

import math
import os
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge, CvBridgeError

class GreenBoxDetector:
    def __init__(self):
        rospy.init_node('vision_node', anonymous=True)
        self.bridge = CvBridge()
        
        # Publisher untuk koordinat
        self.coord_pub = rospy.Publisher('/target_coordinates', Point, queue_size=1)
        
        # Subscriber kamera
        self.image_sub = rospy.Subscriber("/robot_arm/kamera/image_raw", Image, self.image_callback)
        
        # Pixel-to-world transform — dihitung sekali dari parameter kamera di URDF
        # camera: xyz=(0.8, 0, 2.0), hfov=1.3962634 rad, resolusi 640x480
        # box di atas pedestal (top z=1.03) -> permukaan atas box yg dilihat kamera z=1.07
        _cam_z  = 2.0
        _obj_z  = 1.07                                       # permukaan atas box (pedestal 1.03 + box 0.04)
        _hfov   = 1.3962634
        _img_w  = 640
        _img_h  = 480
        _h      = _cam_z - _obj_z                           # 0.93 m
        _fx     = (_img_w / 2.0) / math.tan(_hfov / 2.0)   # focal length ≈ 381.4 px
        self.mpp     = _h / _fx                             # ≈ 0.00278 m/px
        self.cam_x   = 0.8
        self.img_cx  = _img_w / 2.0   # 320
        self.img_cy  = _img_h / 2.0   # 240

        # Throttling: Jangan kirim koordinat terlalu cepet (0.5 detik sekali cukup)
        self.last_publish_time = rospy.Time.now()

        self.has_display = os.environ.get('DISPLAY', '') != ''

        rospy.loginfo("Mata robot online! Mencari kotak hijau...")

    def image_callback(self, data):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            rospy.logerr(e)
            return

        # 1. Image Processing biar deteksi makin jernih
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        lower_green = np.array([40, 50, 50])
        upper_green = np.array([80, 255, 255])
        
        mask = cv2.inRange(hsv_image, lower_green, upper_green)
        
        # Buang bintik-bintik kecil (Noise)
        kernel = np.ones((5,5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        # 2. Cari Contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            c = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(c)

            if area > 150: # Threshold area sedikit dinaikkan biar lebih stabil
                x, y, w, h = cv2.boundingRect(c)
                cx, cy = int(x + w/2), int(y + h/2)

                # Gambar marker di layar buat kita mantau
                cv2.rectangle(cv_image, (x, y), (x+w, y+h), (0, 255, 0), 2)
                cv2.circle(cv_image, (cx, cy), 5, (0, 0, 255), -1)

                # 3. Transformasi Piksel ke Dunia Nyata
                delta_x_meter = (cy - self.img_cy) * self.mpp
                delta_y_meter = (cx - self.img_cx) * self.mpp

                obj_x_world = self.cam_x + delta_x_meter
                obj_y_world = delta_y_meter

                # 4. Publish dengan Throttling (Biar MoveIt nggak pusing)
                current_time = rospy.Time.now()
                if (current_time - self.last_publish_time).to_sec() > 1.0:
                    target_point = Point()
                    target_point.x = obj_x_world
                    target_point.y = obj_y_world
                    target_point.z = 1.05 # Center box (grasp z) = pedestal 1.03 + setengah box
                    
                    self.coord_pub.publish(target_point)
                    self.last_publish_time = current_time
                    rospy.loginfo(f"TARGET DIKUNCI: X={obj_x_world:.3f}, Y={obj_y_world:.3f}")
            else:
                rospy.loginfo_throttle(5, "Objek terlalu kecil...")
        else:
            rospy.loginfo_throttle(5, "Kotak hijau nggak kelihatan.")

        # Tampilan visual (hanya kalau ada display)
        if self.has_display:
            cv2.imshow("Pandangan Robot", cv_image)
            cv2.waitKey(3)

if __name__ == '__main__':
    try:
        detector = GreenBoxDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        cv2.destroyAllWindows()