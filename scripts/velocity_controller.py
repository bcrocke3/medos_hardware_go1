#!/usr/bin/env python3.7
import enum
import rospy
# from std_msgs.msg import String
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty
import sys

sys.path.append('/home/unitree/Desktop/catkin_ws/src/unitree_legged_sdk/lib/python/arm64')

import robot_interface as sdk

class RobotMode(enum.Enum):
    UNSET = 0
    STAND = 1
    WALK = 2


class VelocityController:

    def __init__(self):
        rospy.init_node('cairo_velocity_controller', anonymous=True)
        rospy.Subscriber('cairo_go1/cmd_vel', Twist, self._onReceiveCmdVelMsg)
        rospy.Subscriber('cairo_go1/set_stand_mode', Empty, self._onReceiveStandMsg)
        rospy.Subscriber('cairo_go1/set_walk_mode', Empty, self._onReceiveWalkMsg)
        rospy.Subscriber('cairo_go1/print_state', Empty, self._onReceivePrintStateMsg)

        # setup dog API calls
        HIGHLEVEL=0xee
        self.udp = sdk.UDP(HIGHLEVEL, 8080, "192.168.123.161", 8082)

        self.cmd = sdk.HighCmd()
        self.state = sdk.HighState()
        self.udp.InitCmdData(self.cmd)

        self._getSDKState()
        self.mode = RobotMode(self.state.mode)

    def _sendAPICommand(self):
        self.udp.SetSend(self.cmd)
        self.udp.Send()

    def _getSDKState(self):
        self.udp.Recv()
        self.udp.GetRecv(self.state)
        
    def _printState(self):
        print("-- STATE --")
        print("Mode: ", self.state.mode)
        print("Gait: ", self.state.gaitType)
        print("Mode-B: ", self.mode.name)

    def _onReceivePrintStateMsg(self, _):
        self._getSDKState()
        self._printState()

    def _isInWalkMode(self):
        self._getSDKState()
        self._printState()
        return self.mode == RobotMode.WALK

    def _onReceiveStandMsg(self, _):
        rospy.loginfo("Received Stand Message")
        self.cmd.mode = 1
        self.cmd.gaitType = 0
        self.mode = RobotMode.STAND
        self._sendAPICommand()

    def _onReceiveWalkMsg(self, _):
        rospy.loginfo("Received Walk Message")
        self.cmd.mode = 2
        self.cmd.gaitType = 1
        self.mode = RobotMode.WALK
        self._sendAPICommand()

    def _onReceiveCmdVelMsg(self, cmd_vel_msg):
        if not self._isInWalkMode():
            rospy.loginfo("Not in walk mode. Ignoring cmd_vel msgs.")
            return
        
        linear_vec = cmd_vel_msg.linear
        angular_vec = cmd_vel_msg.angular

        rospy.loginfo(rospy.get_caller_id() + 'Linear: %s - Angular: %s', linear_vec, angular_vec)
        
        self.cmd.mode = 2 # Walk mode
        self.cmd.gaitType = 1 # walk gait
        self.cmd.velocity = [linear_vec.x, linear_vec.y]
        self.cmd.yawSpeed = angular_vec.z
        self._sendAPICommand()
        self._getSDKState()
        self._printState()

    def runNode(self):
        rospy.spin()


if __name__ == '__main__':
    vel_controller_node = VelocityController()
    vel_controller_node.runNode()


# rostopic pub --once /cairo_go1/cmd_vel geometry_msgs/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
# rostopic pub --once /cairo_go1/cmd_vel geometry_msgs/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.0}}'
# rostopic pub -1 /cairo_go1/set_stand_mode std_msgs/Empty "{}"
# rostopic pub -1 /cairo_go1/set_walk_mode std_msgs/Empty "{}"

