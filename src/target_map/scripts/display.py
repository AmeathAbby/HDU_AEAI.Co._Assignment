#!/usr/bin/env python3
import json
import math
import rospy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

seen = []


def receive(msg):
    result = json.loads(msg.data)
    for item in result['targets']:
        color = item['color']
        x, y = item['xy']
        # 同一目标会连续出现在很多帧中，只合并同色且相距小于 55 cm 的记录。
        if any(c == color and math.hypot(x-a, y-b) < 0.55 for c,a,b in seen):
            continue
        seen.append((color,x,y))
        rospy.loginfo('目标分布 (world, m) %s', seen)
        # 每次发布完整分布，后打开 RViz 也能从锁存消息中看到已发现的目标。
        markers = MarkerArray()
        for i, (c,a,b) in enumerate(seen):
            m = Marker()
            m.header.frame_id = 'world'
            m.ns, m.id, m.type = 'targets', i, Marker.CUBE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = a,b,0.05
            m.pose.orientation.w = 1
            m.scale.x, m.scale.y, m.scale.z = 0.6,0.6,0.1
            m.color.a = 1
            if c == 'red':
                m.color.r = 1
            else:
                m.color.b = 1
            markers.markers.append(m)
        pub.publish(markers)


if __name__ == '__main__':
    rospy.init_node('target_map')
    pub = rospy.Publisher('/patrol/markers', MarkerArray, queue_size=1, latch=True)
    rospy.Subscriber('/vision/targets', String, receive, queue_size=5)
    rospy.spin()
