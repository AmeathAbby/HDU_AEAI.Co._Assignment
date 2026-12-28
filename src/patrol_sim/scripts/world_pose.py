#!/usr/bin/env python3
"""从 Gazebo 模型列表中取出无人机的世界位姿。"""
import time
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped

stamp = 0


def models(msg):
    global stamp
    if 'iris' in msg.name and time.monotonic()-stamp >= 0.018:
        p = PoseStamped()
        p.header.frame_id = 'world'
        # ModelStates 没有时间戳，补上当前仿真时刻供视觉节点同步。
        p.header.stamp = rospy.Time.now()
        p.pose = msg.pose[msg.name.index('iris')]
        stamp = time.monotonic()
        pose_pub.publish(p)


if __name__ == '__main__':
    rospy.init_node('world_pose')
    pose_pub = rospy.Publisher('/patrol/pose', PoseStamped, queue_size=1)
    rospy.Subscriber('/gazebo/model_states', ModelStates, models, queue_size=1)
    rospy.spin()
