#!/usr/bin/env python3
import json
import math
import cv2
import numpy as np
import message_filters
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String

#颜色识别与距离识别
def boxes(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    masks = {
        'red': cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) |
               cv2.inRange(hsv, (170, 120, 70), (179, 255, 255)),
        'blue': cv2.inRange(hsv, (93, 110, 70), (125, 255, 255))}
    for color, mask in masks.items():
        closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        for contour in cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
            x, y, w, h = cv2.boundingRect(contour)
            if min(w, h) < 35 or not 0.78 < w/h < 1.28:
                continue
            if min(x, y, mask.shape[1]-x-w, mask.shape[0]-y-h) < 2:
                continue
            #排除框内图案和起点干扰识别
            roi = mask[y:y+h, x:x+w]
            edges = [roi[:7], roi[-7:], roi[:, :7], roi[:, -7:]]
            if all(cv2.countNonZero(edge) > 0.65*min(w,h) for edge in edges):
                yield color, x+w//2, y+h//2, w, h


def detect(rgb, depth, pose):
    p = pose.pose.position
    if p.z < 1.25:
        return
    bgr = bridge.imgmsg_to_cv2(rgb, 'bgr8')
    zmap = bridge.imgmsg_to_cv2(depth, 'passthrough')
    focal = rgb.width / (2*math.tan(2.0/2))
    found = []
    for color, u, v, width, height in boxes(bgr):
        # 中心附近取有效深度的中位数
        roi = zmap[v-3:v+4, u-3:u+4]
        valid = roi[np.isfinite(roi) & (roi > 0)]
        if not valid.size:
            continue
        z = float(np.median(valid)) * (0.001 if depth.encoding == '16UC1' else 1)
        if not 0.72 < width*z/focal < 1.35:
            continue
        ray = np.array([(rgb.height/2-v)*z/focal, (rgb.width/2-u)*z/focal, -z-0.10])    #相机图像上方对应的是无人机前方，这里要和短期规划复合一下
        q = pose.pose.orientation
        axis = np.array([q.x, q.y, q.z])
        #补位姿换算，AI计算并校验
        delta = ray + 2*np.cross(axis, np.cross(axis, ray)+q.w*ray)
        x, y = p.x+delta[0], p.y+delta[1]
        found.append(dict(color=color, xy=[round(x,2), round(y,2)],
                          distance=round(float(np.linalg.norm(ray)),3)))
    found.sort(key=lambda item: item['distance'])
    result = dict(t=rgb.header.stamp.to_sec(), drone=[p.x,p.y,p.z], targets=found)
    pub.publish(json.dumps(result))
    if found:
        messages = {'red': '爱弥斯识别到红色', 'blue': '爱弥斯识别到蓝色'}
        lines = [
            f"{messages[item['color']]}，无人机位置 ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})，距离 {item['distance']:.2f} m"
            for item in found
        ]
        rospy.loginfo_throttle(0.5, '%s', '\n'.join(lines))


if __name__ == '__main__':
    rospy.init_node('vision')
    bridge = CvBridge()
    pub = rospy.Publisher('/vision/targets', String, queue_size=2)
    sources = [message_filters.Subscriber(topic, typ) for topic, typ in [
        ('/camera/rgb/image_raw', Image), ('/camera/depth/image_raw', Image),
        ('/patrol/pose', PoseStamped)]]
    #msg允许最大误差相差80ms
    sync = message_filters.ApproximateTimeSynchronizer(sources, 15, 0.08)
    sync.registerCallback(detect)
    rospy.spin()
