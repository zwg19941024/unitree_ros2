import argparse
import asyncio
import time
import sys
import math
import requests
import json
from enum import Enum

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Twist_
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient

class Control:
  def __init__(self):
      self.low_cmd = unitree_go_msg_dds__LowCmd_() 
      self.msc = MotionSwitcherClient()
      self.crc = CRC()
      self.lowcmd_publisher = ChannelPublisher("rt/lowcmd", LowCmd_)
  def Init(self):
      self.sport_client = SportClient()
      self.sport_client.SetTimeout(10.0)
      self.sport_client.Init()
      
      self.obstacles_avoid_client = ObstaclesAvoidClient()
      self.obstacles_avoid_client.SetTimeout(3.0)
      self.obstacles_avoid_client.Init()
      #self.obstacles_avoid_client.SwitchSet(True)
      self.msc.SetTimeout(5.0)
      self.msc.Init()
      self.lowcmd_publisher.Init()

      self.sportstate_subscriber = ChannelSubscriber("rt/lf/sportmodestate", SportModeState_)
      self.sportstate_subscriber.Init(self.SportStateMessageHandler, 10)

      self.odom_subscriber = ChannelSubscriber("rt/utlidar/robot_odom", Odometry_)
      self.odom_subscriber.Init(self.OdomMessageHandler, 10)

      self.lowstate_subscriber = ChannelSubscriber("rt/lf/lowstate", LowState_)
      self.lowstate_subscriber.Init(self.LowStateMessageHandler, 10)

      self.twist_subscriber = ChannelSubscriber("rt/cmd_vel", Twist_)
      self.twist_subscriber.Init(self.TwistMessageHandler, 10)
      
      self.move_flag = False
      self.linear_x = 0
      self.linear_y = 0
      self.linear_z = 0
      self.angular_x = 0
      self.angular_y = 0
      self.angular_z = 0
  
  # sport state message handler
  def SportStateMessageHandler(self, msg: SportModeState_):
      local_pose_array = msg.position
      local_quaternion_array = msg.imu_state.quaternion
      self.local_pose_array = local_pose_array
      self.local_quaternion_array = local_quaternion_array
      self.local_rpy2 = msg.imu_state.rpy[2]
      
  # odom message handler
  def OdomMessageHandler(self, msg: Odometry_):
      local_odom_pose_array = [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z]
      local_odom_quaternion_array = [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
      self.local_odom_pose_array = local_odom_pose_array
      self.local_odom_quaternion_array = local_odom_quaternion_array
      
  # lowstate message handler
  def LowStateMessageHandler(self, msg: LowState_):
      self.low_state = msg
      self.battery = msg.bms_state.soc
      
  # twist message handler
  def TwistMessageHandler(self, msg: Twist_):
      self.twist = msg
      self.linear_x = msg.linear.x
      self.linear_y = msg.linear.y
      self.linear_z = msg.linear.z
      self.angular_x = msg.angular.x
      self.angular_y = msg.angular.y
      self.angular_z = msg.angular.z
      print("linear_x", self.linear_x)
      print("linear_y", self.linear_y)
      print("linear_z", self.linear_z)
      print("angular_x", self.angular_x)
      print("angular_y", self.angular_y)
      print("angular_z", self.angular_z)
      if  (self.linear_x != 0 or self.linear_y != 0 or self.angular_z != 0):
          self.move_flag = True
      else:
          self.move_flag = False 
    #       self.sport_client.Move(linear_x, linear_y, angular_z)
    #       await asyncio.sleep(1)
    #   else:
    #       self.sport_client.StopMove()
    
  async def move_task(self):
    # while True:
    #     if self.move_flag:
    #         self.obstacles_avoid_client.UseRemoteCommandFromApi(True)
    #         # if self.linear_x > 0.3:
    #         #     self.linear_x = 0.3
    #         # if math.fabs(self.linear_z) > 0.3:
    #         #     self.linear_z = 0.3 if self.linear_z > 0 else -0.3
    #         self.obstacles_avoid_client.Move(self.linear_x, self.linear_y, self.angular_z)
    #     else:
    #         self.obstacles_avoid_client.Move(0.0, 0.0, 0.0)
    #         self.obstacles_avoid_client.UseRemoteCommandFromApi(False)
    #     await asyncio.sleep(0.1)
    while True:
            if self.move_flag:
                self.sport_client.Move(self.linear_x, self.linear_y, self.angular_z)
            else:
                self.sport_client.StopMove()
            await asyncio.sleep(0.1)
      
async def main():
    control = Control() 
    control.Init()
    asyncio.create_task(control.move_task())
    while True: 
        await asyncio.sleep(1)

if __name__ == '__main__':
    # Create command line argument parser
    parser = argparse.ArgumentParser(description='WebRTC WHIP Service')
    parser.add_argument('--network_id', type=str,
                      default='eth0',
                      help='Network ID')
    
    args = parser.parse_args()

    ChannelFactoryInitialize(0, args.network_id)
    
    asyncio.run(main())
