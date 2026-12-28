#!/usr/bin/env python3

import heapq
import math

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def distance_to_segment(x, y, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy

    if length_sq == 0:
        return math.hypot(x - ax, y - ay)
    # 垂足落在线段外时，最近点就是相应的端点。
    t = ((x - ax) * dx + (y - ay) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    closest_x = ax + t * dx
    closest_y = ay + t * dy
    return math.hypot(x - closest_x, y - closest_y)


def polygon_is_blocked(x, y, vertices, clearance):
    # 先查到各条边的距离，再用交点奇偶性判断是否在多边形内。
    inside = False
    for a, b in zip(vertices, vertices[1:] + vertices[:1]):
        if distance_to_segment(x, y, a, b) <= clearance:
            return True
        # 射线法：从待测点向右发射射线，每穿过一条边就切换内外状态。
        ax, ay = a
        bx, by = b
        if (ay > y) != (by > y):
            crossing_x = ax + (y - ay) * (bx - ax) / (by - ay)
            if x < crossing_x:
                inside = not inside

    return inside


def is_blocked(x, y, mission):
    clearance = mission["clearance"]
    x_min, x_max = mission["bounds"]["x"]
    y_min, y_max = mission["bounds"]["y"]

    if not (x_min + clearance <= x <= x_max - clearance and y_min + clearance <= y <= y_max - clearance):
        return True
    for zone in mission["no_fly_zones"]:
        if zone["type"] == "circle":
            cx, cy = zone["center"]
            if math.hypot(x - cx, y - cy) <= zone["radius"] + clearance:
                return True
        elif zone["type"] == "polygon":
            if polygon_is_blocked(x, y, zone["vertices"], clearance):
                return True
    return False


#---以上为障碍判断，以下为导航，采用A*栅格规划算法（AI给出参考）---
def build_grid(mission):
    x_min, x_max = mission["bounds"]["x"]
    y_min, y_max = mission["bounds"]["y"]
    step = mission["grid_resolution"]

    cols = math.floor((x_max - x_min) / step + 1e-9)
    rows = math.floor((y_max - y_min) / step + 1e-9)

    def to_cell(point):
        #世界坐标 → 所在格子的列和行。
        x, y = point
        return math.floor((x - x_min) / step), math.floor((y - y_min) / step)
    def to_world(cell):
        #格子的列和行 → 格子中心的世界坐标。
        col, row = cell
        return x_min + (col + 0.5) * step, y_min + (row + 0.5) * step
    
    # 留出半个格子的对角线，让格角也保有要求的安全余量
    grid_mission = dict(mission)
    grid_mission["clearance"] += step / math.sqrt(2)

    free_cells = set()
    for col in range(cols):
        for row in range(rows):
            cell = (col, row)
            x, y = to_world(cell)
            if not is_blocked(x, y, grid_mission):
                free_cells.add(cell)

    return free_cells, to_cell, to_world


def astar(start, goal, free_cells):
    def heuristic(cell):
        # 每步只能走一格，曼哈顿距离给出绕障前的最少步数。
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    def tie(cell):
        # 同等总代价时，向右上方巡查优先走东侧通道，保持航点不变。
        return -cell[0] if goal[0] > start[0] and goal[1] > start[1] else cell[0]

    queue = [(heuristic(start), tie(start), 0, start)]
    costs = {start: 0}
    parent = {}

    while queue:
        _, _, cost, current = heapq.heappop(queue)
        if cost != costs[current]:
            # 同一个格子可能多次入队，跳过已被更短路线替代的记录。
            continue
        if current == goal:
            # 先从目标航点倒推，再反转为正确航线
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1]
        col, row = current
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbor = (col + dc, row + dr)
            new_cost = cost + 1
            if neighbor in free_cells and new_cost < costs.get(neighbor, math.inf):
                costs[neighbor] = new_cost
                parent[neighbor] = current
                priority = new_cost + heuristic(neighbor)
                heapq.heappush(queue, (priority, tie(neighbor), new_cost, neighbor))
    return None


def plan_route(mission):
    free_cells, to_cell, to_world = build_grid(mission)
    checkpoints = [mission["home"]] + mission["waypoints"]
    route = [tuple(checkpoints[0])]

    for number, (start, goal) in enumerate(
        zip(checkpoints, checkpoints[1:]), start=1
    ):
        if to_cell(start) not in free_cells or to_cell(goal) not in free_cells:
            raise ValueError("航点落在膨胀区或地图外")
        cells = astar(to_cell(start), to_cell(goal), free_cells)
        rospy.loginfo("飞行雪绒正在规划从航点%s到%s的路径 路径序号%s",start,goal,number)
        if not cells:
            raise ValueError("无可行路线")
        for cell in cells:
            point = to_world(cell)
            if point != route[-1]:
                route.append(point)
        # 格心与指定坐标最多差半格对角线，段尾补回 YAML 里的精确坐标。
        goal_xy = tuple(goal)
        if goal_xy != route[-1]:
            route.append(goal_xy)

    return route


def make_path_message(route, mission):
    path = Path()
    path.header.frame_id = mission["frame_id"]
    path.header.stamp = rospy.Time.now()

    for x, y in route:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = mission["flight_altitude"]
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)

    return path


def select_zones(mission, mask):
    if not isinstance(mask, str) or len(mask) != 4 or any(bit not in "01" for bit in mask):
        raise ValueError("set_round_boundary 必须是四位 0 或 1，例如 1101")
    # 墙体始终生效。按编号取开关，调整 YAML 中的排列顺序不会改变编号。
    zones = list(mission["no_fly_zones"])
    zones.extend(c for c in mission["cylinders"] if mask[c["id"]] == "1")
    return zones


def main():
    rospy.init_node("mission_planner")
    pub = rospy.Publisher("/navigate/path", Path, queue_size=1, latch=True)
    latest = [None]

    def update(msg):
        latest[0] = msg.pose.position

    rospy.Subscriber("/patrol/pose", PoseStamped, update, queue_size=1)
    mission = rospy.get_param("/mission")
    mask = rospy.get_param("~set_round_boundary", "1111")
    zones = select_zones(mission, mask)
    rospy.set_param("/mission/no_fly_zones", zones)
    enabled = [str(i) for i, bit in enumerate(mask) if bit == "1"]
    rospy.loginfo("圆柱开关 %s，启用的圆柱编号：%s", mask, "、".join(enabled) or "无")
    # index 指向下一个必经航点。改道时只重算尚未飞完的部分。
    index = 0
    last_zones = None
    warned = False
    rate = rospy.Rate(5, reset=True)
    while not rospy.is_shutdown():
        pos = latest[0]
        zones = rospy.get_param("/mission/no_fly_zones")
        mission["no_fly_zones"] = zones
        if pos and index < len(mission["waypoints"]) - 1:
            gx, gy = mission["waypoints"][index]
            if math.hypot(pos.x-gx, pos.y-gy) <= 0.09:
                index += 1
        # 末点仍由飞控确认到达，避免重规划把悬停点当成返航点。
        # 0.30 m 为跟踪时的停车阈值，规划仍按配置的 0.40 m 留量。
        danger = pos and is_blocked(pos.x, pos.y, dict(mission, clearance=0.30))
        if danger:
            if not warned:
                pub.publish(make_path_message([], mission))
                rospy.logwarn("接近禁飞区，停止推进")
            warned = True
        elif zones != last_zones or warned:
            pub.publish(make_path_message([], mission))
            start = [pos.x, pos.y] if pos else mission["home"]
            try:
                route = plan_route(dict(mission, home=start,
                                        waypoints=mission["waypoints"][index:]))
                pub.publish(make_path_message(route, mission))
                rospy.loginfo("规划完成，剩余 %d 个路径点", len(route))
                last_zones, warned = zones, False
            except ValueError as error:
                rospy.logwarn_throttle(3, str(error))
                warned = True
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
