#!/usr/bin/env python3
import rospy
import math
import tf
import tf2_ros

from geometry_msgs.msg import Twist, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from zlac8015d import Controller


class ZLACDriver:

    def __init__(self):
        rospy.init_node("zlac_driver_node")

        # ===== Thông số robot =====
        self.WHEEL_RADIUS = 0.063
        self.WHEEL_BASE = 0.259

        self.MAX_LINEAR = 0.2
        self.MAX_ANGULAR = 1.0

        # ===== Motor =====
        self.motors = Controller(port="/dev/ttyUSB1")
        self.motors.enable_motor()

        # ===== ROS =====
        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=50)
        rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel_callback)

        self.odom_broadcaster = tf.TransformBroadcaster()
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster()

        # Nếu dùng EKF thì để False — EKF sẽ tự publish TF odom->base_link
        self.publish_odom_tf = rospy.get_param("~publish_odom_tf", False)

        # ===== Static TF: base_link -> laser =====
        static_tf = TransformStamped()
        static_tf.header.stamp = rospy.Time.now()
        static_tf.header.frame_id = "base_link"
        static_tf.child_frame_id = "laser"

        static_tf.transform.translation.x = 0.16
        static_tf.transform.translation.y = 0.0
        static_tf.transform.translation.z = 0.0

        static_tf.transform.rotation.x = 0.0
        static_tf.transform.rotation.y = 0.0
        static_tf.transform.rotation.z = 0.0
        static_tf.transform.rotation.w = 1.0

        self.static_broadcaster.sendTransform(static_tf)

        # ===== Odometry state =====
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.last_time = rospy.Time.now()

        rospy.on_shutdown(self.shutdown_hook)
        rospy.loginfo("ZLAC Driver Node Started")

        self.loop()

    def cmd_vel_callback(self, msg):
        vx = msg.linear.x
        # [SỬA] Giữ quy ước dấu nhất quán: vth dương = quay trái (ROS convention)
        vth = msg.angular.z

        vx  = max(min(vx,  self.MAX_LINEAR),  -self.MAX_LINEAR)
        vth = max(min(vth, self.MAX_ANGULAR), -self.MAX_ANGULAR)

        vL = vx - (vth * self.WHEEL_BASE / 2.0)
        vR = vx + (vth * self.WHEEL_BASE / 2.0)

        rpmL = (vL / (2 * math.pi * self.WHEEL_RADIUS)) * 60.0
        rpmR = (vR / (2 * math.pi * self.WHEEL_RADIUS)) * 60.0

        # Đảo chiều bánh phải (nối dây ngược chiều)
        rpmR = -rpmR

        try:
            self.motors.set_rpm(int(rpmL), int(rpmR))
        except Exception as e:
            rospy.logwarn("Motor error: %s", e)

    def loop(self):
        rate = rospy.Rate(30)

        while not rospy.is_shutdown():
            try:
                current_time = rospy.Time.now()
                rpmL, rpmR = self.motors.get_rpm()

                # rpm -> m/s
                vL =  (rpmL * 2 * math.pi / 60.0) * self.WHEEL_RADIUS
                vR = -(rpmR * 2 * math.pi / 60.0) * self.WHEEL_RADIUS  # đảo bánh phải

                # robot velocity
                vx  = (vR + vL) / 2.0
                vth = (vR - vL) / self.WHEEL_BASE  # [SỬA] bỏ dấu âm dư thừa

                dt = (current_time - self.last_time).to_sec()
                if dt <= 0:
                    dt = 0.01

                # integrate odom
                self.x  += vx * math.cos(self.th) * dt
                self.y  += vx * math.sin(self.th) * dt
                self.th += vth * dt
                self.th  = math.atan2(math.sin(self.th), math.cos(self.th))

                odom_quat = tf.transformations.quaternion_from_euler(0, 0, self.th)

                # ===== TF: odom -> base_link =====
                # [SỬA] Thêm broadcast TF — bắt buộc khi KHÔNG dùng EKF
                if self.publish_odom_tf:
                    self.odom_broadcaster.sendTransform(
                        (self.x, self.y, 0.0),
                        odom_quat,
                        current_time,
                        "base_link",
                        "odom"
                    )

                # ===== ODOM MSG =====
                odom = Odometry()
                odom.header.stamp = current_time
                odom.header.frame_id = "odom"
                odom.child_frame_id = "base_link"

                odom.pose.pose.position.x = self.x
                odom.pose.pose.position.y = self.y
                odom.pose.pose.position.z = 0.0
                odom.pose.pose.orientation = Quaternion(*odom_quat)

                # [SỬA] Thêm covariance — EKF bắt buộc cần, không được để 0
                # Điều chỉnh các giá trị này theo chất lượng encoder thực tế
                odom.pose.covariance = [
                    0.01, 0,    0,    0,    0,    0,
                    0,    0.01, 0,    0,    0,    0,
                    0,    0,    1e6,  0,    0,    0,
                    0,    0,    0,    1e6,  0,    0,
                    0,    0,    0,    0,    1e6,  0,
                    0,    0,    0,    0,    0,    0.05
                ]

                odom.twist.twist.linear.x  = vx
                odom.twist.twist.linear.y  = 0.0
                odom.twist.twist.angular.z = vth

                odom.twist.covariance = [
                    0.01, 0,    0,    0,    0,    0,
                    0,    1e6,  0,    0,    0,    0,
                    0,    0,    1e6,  0,    0,    0,
                    0,    0,    0,    1e6,  0,    0,
                    0,    0,    0,    0,    1e6,  0,
                    0,    0,    0,    0,    0,    0.05
                ]

                self.odom_pub.publish(odom)

                self.last_time = current_time
                rate.sleep()

            except Exception as e:
                rospy.logwarn("Loop error: %s", e)
                rate.sleep()

    def shutdown_hook(self):
        rospy.loginfo("Stopping robot...")
        try:
            self.motors.set_rpm(0, 0)
            self.motors.disable_motor()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        ZLACDriver()
    except rospy.ROSInterruptException:
        pass
