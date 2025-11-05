#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Pose2D, Twist
import math
from collections import deque

class WaypointController:
    def __init__(self):
        rospy.init_node('waypoint_controller')

        # self.last_pose_time = None  # Tracks last valid pose message
        # self.pose_timeout = 1.0     # seconds

        self.pose = Pose2D()
        self.waypoints = deque()

        # Parameters
        self.distance_tolerance = 0.15  # meters
        self.angle_tolerance = 0.2     # radians

        self.max_linear_speed = 0.15     # m/s
        self.max_angular_speed = 0.75   # rad/s

        # Control gains
        self.kp_x = 1.0
        self.kp_y = 1.0
        self.kp_theta = 1.5

        # ROS pub/sub
        rospy.Subscriber('/cairo_go1/pose', Pose2D, self.pose_callback)
        rospy.Subscriber('/cairo_go1/waypoint', Pose2D, self.waypoint_callback)
        self.cmd_pub = rospy.Publisher('/cairo_go1/cmd_vel', Twist, queue_size=10)

        self.control_loop()

    def pose_callback(self, msg):
        self.pose = msg
        self.last_pose_time = rospy.Time.now()

    def waypoint_callback(self, msg):
        rospy.loginfo("Received new waypoint: (%.2f, %.2f, %.2f)", msg.x, msg.y, msg.theta)
        self.waypoints.append(msg)

    def control_loop(self):
        rate = rospy.Rate(20)  # 20 Hz control loop
        while not rospy.is_shutdown():

            if self.waypoints:

                # Check for valid and recent pose
                # if self.last_pose_time is None:
                #     rospy.logwarn_throttle(5, "No pose received yet.")
                #     self.cmd_pub.publish(Twist())
                #     rate.sleep()
                #     continue

                # time_since_last_pose = (rospy.Time.now() - self.last_pose_time).to_sec()
                # if time_since_last_pose > self.pose_timeout:
                #     rospy.logwarn_throttle(5, "Pose data is stale. Skipping control.")
                #     self.cmd_pub.publish(Twist())
                #     rate.sleep()
                #     continue

                # compute command
                target = self.waypoints[0]
                cmd = self.compute_command(target)
                self.cmd_pub.publish(cmd)

                if self.goal_reached(target):
                    rospy.loginfo("Reached waypoint: (%.2f, %.2f, %.2f)", target.x, target.y, target.theta)
                    self.waypoints.popleft()
            else:
                self.cmd_pub.publish(Twist())  # No command (robot stays still)

            rate.sleep()

    def compute_command(self, target):
        cmd = Twist()

        theta = self.pose.theta

        # Compute position error
        dx = target.x - self.pose.x
        dy = target.y - self.pose.y
        dtheta = self.normalize_angle(target.theta - self.pose.theta)
        rospy.loginfo("error: dx, dy, dtheta: " + str(dx) + ", " + str(dy) + ", " + str(dtheta))

        # Robot frame error
        error_x =  dx * math.cos(theta) + dy * math.sin(theta)
        error_y = -dx * math.sin(theta) + dy * math.cos(theta)

        # Apply proportional control
        cmd.linear.x = self.kp_x * error_x
        cmd.linear.y = self.kp_y * error_y
        cmd.angular.z = self.kp_theta * dtheta

        # Clamp to max speeds
        cmd.linear.x = max(-self.max_linear_speed, min(self.max_linear_speed, cmd.linear.x))
        cmd.linear.y = max(-self.max_linear_speed, min(self.max_linear_speed, cmd.linear.y))
        cmd.angular.z = max(-self.max_angular_speed, min(self.max_angular_speed, cmd.angular.z))

        return cmd

    def goal_reached(self, target):
        dx = target.x - self.pose.x
        dy = target.y - self.pose.y
        dtheta = self.normalize_angle(target.theta - self.pose.theta)

        distance_error = math.hypot(dx, dy)

        # return distance_error < self.distance_tolerance
        return (distance_error < self.distance_tolerance and
                abs(dtheta) < self.angle_tolerance)

    @staticmethod
    def normalize_angle(angle):
        """Normalize angle to be between -pi and pi"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

if __name__ == '__main__':
    try:
        WaypointController()
    except rospy.ROSInterruptException:
        pass


    # rostopic pub -1 /cairo_go1/waypoint geometry_msgs/Pose2D "{x: 0.0, y: -0.5, theta: 3.1416}"

