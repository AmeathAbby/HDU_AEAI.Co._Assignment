#!/usr/bin/env python3
import math
import threading
import time
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, ExtendedState
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Path

state, landed = State(), ExtendedState()
world = local = route = target = None
stamp = local_stamp = 0

#在Gazebo中跟踪世界坐标路径，通过MAVROS下发局部坐标目标
def world_position(msg):
    global world, stamp
    world, stamp = msg.pose.position, time.monotonic()


def position(msg):
    global local, local_stamp
    local, local_stamp = msg.pose.position, time.monotonic()


def stream():
    #短期目标航点发布
    while not rospy.is_shutdown():
        point = target
        if point is not None:
            msg = PoseStamped()
            msg.header.stamp = rospy.Time.now()
            msg.pose.orientation.w = 1
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = point
            setpoint.publish(msg)
        time.sleep(0.025)


def main():
    global setpoint, target
    rospy.init_node('flight_control')
    setpoint = rospy.Publisher('/mavros/setpoint_position/local', PoseStamped, queue_size=5)
    rospy.Subscriber('/patrol/pose', PoseStamped, world_position, queue_size=1)
    rospy.Subscriber('/mavros/local_position/pose', PoseStamped, position, queue_size=1)
    for topic, kind, key in [('/mavros/state', State, 'state'),
                             ('/mavros/extended_state', ExtendedState, 'landed'),
                             ('/navigate/path', Path, 'route')]:
        rospy.Subscriber(topic, kind, lambda msg, k=key: globals().update({k: msg}), queue_size=1)
    mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
    arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
    altitude = rospy.get_param('/mission/flight_altitude')
    rate = rospy.Rate(25, reset=True)
    while not rospy.is_shutdown():
        if (state.connected and route and route.poses and world and local
                and time.monotonic()-min(stamp, local_stamp) < 0.5):
            break
        rate.sleep()
    if rospy.is_shutdown() or state.armed:
        return
    hx, hy = rospy.get_param('/mission/home')
    if math.hypot(world.x-hx, world.y-hy) > 0.2:
        raise RuntimeError('出生点和 home 不一致')
    waypoints = {tuple(w) for w in rospy.get_param('/mission/waypoints')}
    target = (local.x, local.y, local.z)
    threading.Thread(target=stream, daemon=True).start()
    last = rospy.get_time()
    while not rospy.is_shutdown() and not state.armed:
        if rospy.get_time()-last > 2:
            last = rospy.get_time()
            if state.mode != 'OFFBOARD':
                mode(0, 'OFFBOARD')
            elif route and route.poses:
                arm(True)
        rate.sleep()
    rospy.loginfo('起飞，目标高度 %.2f m', altitude)
    active = None
    cruise = False
    returned = False
    while not rospy.is_shutdown() and state.armed:
        if state.mode != 'OFFBOARD' or time.monotonic()-min(stamp, local_stamp) > 1:
            rospy.logerr('控制模式改变或定位超时，中止巡查')
            break
        p, path = world, route
        # 新路径从头跟踪。收到空路径时锁定当前水平位置，等规划完成。
        if path is not active:
            active, i = path, 0
            goal_x, goal_y = p.x, p.y
        if not cruise and abs(p.z-altitude) < 0.10:
            cruise = True
        if cruise and active.poses:
            points = active.poses
            # 栅格点间隔只有 10 cm。普通点允许前瞻，原航点要靠近后再转弯。
            while i < len(points)-1:
                q = points[i].pose.position
                tolerance = 0.09 if (q.x, q.y) in waypoints else 0.23
                if math.hypot(q.x-p.x, q.y-p.y) > tolerance:
                    break
                i += 1
            q = points[i].pose.position
            goal_x, goal_y = q.x, q.y
            rospy.loginfo_throttle(2, '巡查 %d/%d xyz=(%.2f,%.2f,%.2f)', i+1,len(points),p.x,p.y,p.z)
            if i == len(points)-1 and math.hypot(q.x-p.x, q.y-p.y) < 0.10:
                returned = True
                rospy.loginfo('返航到达')
                break
        # PX4 局部坐标随估计器漂移，每周期按 Gazebo 实测位置更新偏差。
        estimate = local
        target = (estimate.x + (goal_x-p.x), estimate.y + (goal_y-p.y),
                  estimate.z + (altitude-p.z))
        rate.sleep()

    while not rospy.is_shutdown() and state.armed:
        if state.mode != 'AUTO.LAND':
            mode(0, 'AUTO.LAND')
        rospy.sleep(1)
    target = None
    if landed.landed_state == ExtendedState.LANDED_STATE_ON_GROUND and not state.armed:
        rospy.loginfo('无人机已着陆')


if __name__ == '__main__':
    main()
