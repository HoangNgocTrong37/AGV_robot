#!/usr/bin/env python3
"""
ROS 1 Noetic Base Driver for AGV Differential Drive (Arduino Nano 50Hz PID + INA219)

Subscribes:
  - /cmd_vel (geometry_msgs/Twist)

Publishes:
  - /odom (nav_msgs/Odometry) + TF (odom -> base_link)
  - /battery_state (sensor_msgs/BatteryState)
  - /wheel_ticks (std_msgs/Float32MultiArray): [encL, encR, busV, curr_mA]
"""

import math
import threading
import time
import serial
import rospy
import tf
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Float32MultiArray


class AgvBaseDriver:
    def __init__(self):
        rospy.init_node("agv_base_driver", anonymous=False)

        # Load parameters
        self.port = rospy.get_param("~port", "/dev/ttyUSB0")
        self.baud = int(rospy.get_param("~baud", 115200))
        self.wheel_diameter = float(rospy.get_param("~wheel_diameter", 0.065))
        self.wheel_base = float(rospy.get_param("~wheel_base", 0.210))
        self.ticks_per_rev = float(rospy.get_param("~ticks_per_rev", 495.0))
        self.max_linear = float(rospy.get_param("~max_linear_vel", 0.35))
        self.max_angular = float(rospy.get_param("~max_angular_vel", 1.50))
        self.max_wheel_tps = float(rospy.get_param("~max_wheel_tps", 950.0))
        self.cmd_timeout = float(rospy.get_param("~cmd_timeout", 0.50))
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.publish_tf = bool(rospy.get_param("~publish_tf", True))
        self.batt_full_v = float(rospy.get_param("~battery_full_v", 8.4))
        self.batt_empty_v = float(rospy.get_param("~battery_empty_v", 6.6))

        self.wheel_circ = math.pi * self.wheel_diameter
        self.meters_per_tick = self.wheel_circ / self.ticks_per_rev

        # Pose state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_enc_l = None
        self.prev_enc_r = None
        self.prev_ms = None

        # Command state
        self.lock = threading.Lock()
        self.target_tps_l = 0.0
        self.target_tps_r = 0.0
        self.last_cmd_time = rospy.Time(0)
        self.sent_zero = True

        # Publishers & TF
        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=20)
        self.batt_pub = rospy.Publisher("/battery_state", BatteryState, queue_size=5)
        self.ticks_pub = rospy.Publisher("/wheel_ticks", Float32MultiArray, queue_size=20)
        self.joint_pub = rospy.Publisher("/joint_states", JointState, queue_size=10)
        self.tf_br = tf.TransformBroadcaster()

        # Connect Serial to Arduino Nano
        rospy.loginfo("Connecting to Arduino Nano on %s @ %d...", self.port, self.baud)
        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        time.sleep(2.2)  # Wait for Arduino Nano auto-reset on serial open
        self.ser.reset_input_buffer()
        self.ser.write(b"Z\n")
        self.ser.flush()
        rospy.loginfo(
            "AGV Base Driver ready (D=%.3fm, L=%.3fm, ticks/rev=%.1f, m/tick=%.6f)",
            self.wheel_diameter, self.wheel_base, self.ticks_per_rev, self.meters_per_tick
        )

        rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel_cb, queue_size=10)
        rospy.on_shutdown(self.shutdown)

        # Periodic command sender (20Hz) to keep Arduino 500ms watchdog fed
        self.tx_timer = rospy.Timer(rospy.Duration(0.05), self.tx_timer_cb)

    def cmd_vel_cb(self, msg):
        v = max(-self.max_linear, min(self.max_linear, msg.linear.x))
        w = max(-self.max_angular, min(self.max_angular, msg.angular.z))

        # Differential drive inverse kinematics
        v_l = v - (w * self.wheel_base * 0.5)
        v_r = v + (w * self.wheel_base * 0.5)

        tps_l = (v_l / self.wheel_circ) * self.ticks_per_rev
        tps_r = (v_r / self.wheel_circ) * self.ticks_per_rev

        # Preserve turn ratio if either wheel exceeds max_wheel_tps
        peak = max(abs(tps_l), abs(tps_r))
        if peak > self.max_wheel_tps and peak > 1e-6:
            scale = self.max_wheel_tps / peak
            tps_l *= scale
            tps_r *= scale

        with self.lock:
            self.target_tps_l = tps_l
            self.target_tps_r = tps_r
            self.last_cmd_time = rospy.Time.now()
            self.sent_zero = False

    def tx_timer_cb(self, _event):
        if rospy.is_shutdown():
            return
        now = rospy.Time.now()
        with self.lock:
            age = (now - self.last_cmd_time).to_sec()
            if age <= self.cmd_timeout:
                cmd = "V %.1f %.1f\n" % (self.target_tps_l, self.target_tps_r)
                self.sent_zero = (abs(self.target_tps_l) < 1e-3 and abs(self.target_tps_r) < 1e-3)
            elif not self.sent_zero:
                cmd = "V 0 0\n"
                self.target_tps_l = 0.0
                self.target_tps_r = 0.0
                self.sent_zero = True
            else:
                return
        try:
            self.ser.write(cmd.encode("ascii"))
        except serial.SerialException as exc:
            rospy.logerr_throttle(2.0, "Serial TX error: %s", exc)

    def process_telemetry(self, line):
        if not line.startswith("T,"):
            return
        parts = line.split(",")
        if len(parts) != 13:
            return
        try:
            ms = int(parts[1])
            enc_l = int(parts[2])
            enc_r = int(parts[3])
            bus_v = float(parts[4])
            curr_ma = float(parts[5])
        except ValueError:
            return

        now = rospy.Time.now()

        # Publish /wheel_ticks [left_ticks, right_ticks, bus_voltage, current_mA]
        arr = Float32MultiArray()
        arr.data = [float(enc_l), float(enc_r), bus_v, curr_ma]
        self.ticks_pub.publish(arr)

        # Publish /joint_states & wheel/caster TFs directly on Pi clock (prevents laptop TF_OLD_DATA)
        js = JointState()
        js.header.stamp = now
        js.name = ["left_wheel_joint", "right_wheel_joint"]
        rad_per_tick = (2.0 * math.pi) / self.ticks_per_rev
        ang_l = enc_l * rad_per_tick
        ang_r = enc_r * rad_per_tick
        js.position = [ang_l, ang_r]
        self.joint_pub.publish(js)

        if self.publish_tf:
            ql = tf.transformations.quaternion_from_euler(0.0, ang_l, 0.0)
            qr = tf.transformations.quaternion_from_euler(0.0, ang_r, 0.0)
            self.tf_br.sendTransform((0.0, 0.105, 0.0), ql, now, "left_wheel_link", self.base_frame)
            self.tf_br.sendTransform((0.0, -0.105, 0.0), qr, now, "right_wheel_link", self.base_frame)
            self.tf_br.sendTransform((0.185, 0.0, -0.0175), (0.0, 0.0, 0.0, 1.0), now, "caster_wheel_link", self.base_frame)

        # Publish /battery_state
        if bus_v > 0.0:
            batt = BatteryState()
            batt.header.stamp = now
            batt.voltage = bus_v
            batt.current = -curr_ma / 1000.0  # Convention: negative when discharging
            pct = (bus_v - self.batt_empty_v) / max(0.1, self.batt_full_v - self.batt_empty_v)
            batt.percentage = max(0.0, min(1.0, pct))
            batt.present = True
            self.batt_pub.publish(batt)

        # Odometry integration from cumulative ticks
        if self.prev_enc_l is None:
            self.prev_enc_l = enc_l
            self.prev_enc_r = enc_r
            self.prev_ms = ms
            return

        dl_ticks = enc_l - self.prev_enc_l
        dr_ticks = enc_r - self.prev_enc_r
        dt = (ms - self.prev_ms) / 1000.0
        self.prev_enc_l = enc_l
        self.prev_enc_r = enc_r
        self.prev_ms = ms

        # Guard against Nano reset or invalid dt
        if dt <= 0.001 or dt > 1.0 or abs(dl_ticks) > 3000 or abs(dr_ticks) > 3000:
            return

        ds_l = dl_ticks * self.meters_per_tick
        ds_r = dr_ticks * self.meters_per_tick
        ds = 0.5 * (ds_l + ds_r)
        dtheta = (ds_r - ds_l) / self.wheel_base

        # Midpoint Runge-Kutta integration
        mid_theta = self.theta + 0.5 * dtheta
        self.x += ds * math.cos(mid_theta)
        self.y += ds * math.sin(mid_theta)
        self.theta = math.atan2(math.sin(self.theta + dtheta), math.cos(self.theta + dtheta))

        vx = ds / dt
        wz = dtheta / dt

        q = tf.transformations.quaternion_from_euler(0.0, 0.0, self.theta)

        if self.publish_tf:
            self.tf_br.sendTransform(
                (self.x, self.y, 0.0),
                q,
                now,
                self.base_frame,
                self.odom_frame,
            )

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = Quaternion(*q)
        odom.pose.covariance = [
            0.01, 0, 0, 0, 0, 0,
            0, 0.01, 0, 0, 0, 0,
            0, 0, 99999, 0, 0, 0,
            0, 0, 0, 99999, 0, 0,
            0, 0, 0, 0, 99999, 0,
            0, 0, 0, 0, 0, 0.03,
        ]
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = [
            0.01, 0, 0, 0, 0, 0,
            0, 0.01, 0, 0, 0, 0,
            0, 0, 99999, 0, 0, 0,
            0, 0, 0, 99999, 0, 0,
            0, 0, 0, 0, 99999, 0,
            0, 0, 0, 0, 0, 0.03,
        ]
        self.odom_pub.publish(odom)

    def spin(self):
        while not rospy.is_shutdown():
            try:
                raw = self.ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self.process_telemetry(line)
            except serial.SerialException as exc:
                rospy.logerr_throttle(2.0, "Serial RX error: %s", exc)
                time.sleep(0.1)

    def shutdown(self):
        rospy.loginfo("Stopping motors and closing serial port...")
        try:
            self.tx_timer.shutdown()
        except Exception:
            pass
        try:
            if self.ser and self.ser.is_open:
                self.ser.write(b"S\n")
                self.ser.flush()
                time.sleep(0.1)
                self.ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        driver = AgvBaseDriver()
        driver.spin()
    except rospy.ROSInterruptException:
        pass
