#!/usr/bin/env python3
# -- coding: utf-8 --

import os
import sys
import rospy
import math
import random
import time
import numpy as np
import copy
import scipy.interpolate as interp
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Point32, Point, Vector3
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Int16, Float32
from macaron_6.msg import erp_read
import heapq

class MissionTracking:
    def __init__(self):
        rospy.init_node('mission_tracking_node')

        # 기본 파라미터 설정
        self.raw = [] 
        self.offset = 3  # 도로 폭 (미터)
        self.center_offset = 1.2  # center 이격 거리
        self.noise_offset = 1.8  # noise 허용 거리
        self.look_distance = 1.5  # 추종 거리
        self.coefficient = 1.0  # 보정치
        self.min_dis = 1  # 최소 거리
        self.max_dis = 3  # 최대 거리

        # RANSAC 파라미터
        self.ransac_num_iter = 100
        self.ransac_dis = 0.3

        # 필터 및 상태 변수
        self.detect_flag = False
        self.out_point_dis = []
        self.out_point_ransac = []
        self.append_noise = []
        self.check_num = 3  # 최소 검출 개수
        self.ex_center_offset = 1.5  # 대체 center 이격 거리
        self.ex_follow_point = [2, 0]  # 대체 추종 점

        # 필터 키고 끄기
        self.distance_filter_flag = False
        self.distance_filter_left_flag = True
        self.distance_filter_right_flag = True

        # RANSAC 및 라인 관련 변수
        self.num_it = 100
        self.t_dis = 0.3
        self.line_offset = 0.3
        self.triangle_center_points = []

        # ROS Publisher 및 Subscriber 설정
        self.marker_array_pub = rospy.Publisher('/marker_array', MarkerArray, queue_size=1)
        rospy.Subscriber('/cone', PointCloud, self.point_callback)
        
    def point_callback(self, input_rosmsg):
        start_time = time.time()

        # 색상에 따른 콘 분류
        blue_cones = []
        yellow_cones = []
        noises = []
        self.raw = []
        
        min_dis = float('inf')
        cnt_l = 0
        cnt_r = 0

        for point in input_rosmsg.points:
            self.raw.append([point.x, point.y])   
            dis = np.sqrt(point.x**2 + point.y**2)

            if 0.2 < point.x < 5 and -3.0 < point.y < -0.2:  # 파란 콘
                blue_cones.append([point.x, point.y])
                cnt_r += 1
                min_dis = min(min_dis, dis)
                
            elif 0.2 < point.x < 5 and 0.2 < point.y < 3.0:  # 노란 콘
                yellow_cones.append([point.x, point.y])
                cnt_l += 1
                min_dis = min(min_dis, dis)
                
            else:  # 노이즈 처리 (추후 활용 예정)
                pass

        # 콘 정렬 및 노이즈 체크
        left_cones = yellow_cones
        right_cones = blue_cones

        left_cones.sort(key=lambda x: x[0])
        right_cones.sort(key=lambda x: x[0])

        left_cones.insert(0, [0, self.offset / 2])
        right_cones.insert(0, [0, -self.offset / 2])

        left_cones = self.noise_check(left_cones, noises, noise_offset=1.8)
        right_cones = self.noise_check(right_cones, noises, noise_offset=1.8)

        final_left_cones = []
        final_right_cones = []

        if len(left_cones) < self.check_num or len(right_cones) < self.check_num:
            self.detect_flag = False
            follow_point = self.ex_follow_point
        else:
            self.detect_flag = True
            final_left_cones = self.distance_filter_for_far_point(
                self.fit_curve_ransac(self.distance_filter_for_left(left_cones), self.num_it, self.t_dis))
            final_right_cones = self.distance_filter_for_far_point(
                self.fit_curve_ransac(self.distance_filter_for_right(right_cones), self.num_it, self.t_dis))
                
        center_points = []
        selected_points = []
        triangle_points = []
        if self.detect_flag:
            right_line, right_line_len = self.linear(final_right_cones, self.line_offset)
            left_line, left_line_len = self.linear(final_left_cones, self.line_offset)

            final_left_cones = final_left_cones[1:]
            final_right_cones = final_right_cones[1:]
            
            if len(final_left_cones) > 0 and len(final_right_cones) > 0:
                center_offset = self.line_offset_check(left_cones=final_left_cones, right_cones=final_right_cones) / 2
                center_offset = self.ex_center_offset if (center_offset > 2 or center_offset < 1) else center_offset

                if right_line_len > left_line_len:
                    center_points, center_line_len = self.dot_maker_only_left(final_left_cones, final_right_cones, center_offset)
                else:
                    center_points, center_line_len = self.dot_maker_only_right(final_left_cones, final_right_cones, center_offset)

                path_len = self.distance_sum(center_points)

                center_points = self.distance_sort(center_points)

                right_curve_ = self.find_intersection(final_right_cones, d=2.5, r=0.05)
                left_curve_ = self.find_intersection(final_left_cones, d=2.5, r=0.05)
                curve_ = self.find_intersection(center_points, d=2.5, r=0.05)

                def find_max_abs_y_cone(cones):
                    return max(cones, key=lambda cone: (cone[1]))
                
                def find_min_abs_y_cone(cones):
                    return min(cones, key=lambda cone: (cone[1]))

                left_max_y_cone = find_max_abs_y_cone(left_cones)
                right_min_y_cone = find_min_abs_y_cone(right_cones)
                center_x = (left_max_y_cone[0] + right_min_y_cone[0]) / 2
                center_y = (left_max_y_cone[1] + right_min_y_cone[1]) / 2
                center_line = []

                if right_curve_ == -1 or left_curve_ == -1:
                    if cnt_r > cnt_l:
                        for i in range(len(final_left_cones)-1):
                            center_line.append(self.curve_maker_only_left(final_left_cones[i+1], final_left_cones[i], 1))
                            center_line.append(self.curve_maker_only_right(final_left_cones[i], final_left_cones[i+1], 1))
                            planner = PathPlanner(start=[0,0], obstacles=self.raw, safe_distance=1.4, search_radius=5, goal=center_line[-1])
                            path, goal = planner.a_star()
                            center_points = path
                            follow_point = center_points[-1]
                            self.vis_marker_array(yellow_cones, blue_cones, final_right_cones, final_left_cones, center_points, follow_point)
                    
                    elif cnt_r == cnt_l:
                        planner = PathPlanner(start=[0,0], obstacles=self.raw, safe_distance=1.4, search_radius=5, goal=[center_x, center_y])
                        path, goal = planner.a_star()
                        center_points = path
                        follow_point = center_points[-1]
                        self.vis_marker_array(yellow_cones, blue_cones, final_right_cones, final_left_cones, center_points, follow_point)
                    
                    else:
                        for i in range(len(final_right_cones)-1):
                            center_line.append(self.curve_maker_only_left(final_right_cones[i+1], final_right_cones[i], 1))
                            center_line.append(self.curve_maker_only_right(final_right_cones[i], final_right_cones[i+1], 1))
                            planner = PathPlanner(start=[0,0], obstacles=self.raw, safe_distance=1.4, search_radius=5, goal=center_line[-1])
                            path, goal = planner.a_star()
                            center_points = path
                            follow_point = center_points[-1]
                            self.vis_marker_array(yellow_cones, blue_cones, final_right_cones, final_left_cones, center_points, follow_point)
            
                else:
                    if center_points is not None:
                        if path_len > 1.5:
                            for p in center_points:
                                if np.sqrt(p[0]**2 + p[1]**2) >= self.look_distance:
                                    follow_point = p
                                    break
                        else:
                            follow_point = center_points[-1]

                self.vis_marker_array(yellow_cones, blue_cones, final_right_cones, final_left_cones, center_points, follow_point)

        # 스텝 시간 출력
        elapsed_time = time.time() - start_time
        rospy.loginfo(f"Processing time: {elapsed_time:.4f} seconds")

    def distance_sort(self, points):
        # 주어진 점들을 거리 기준으로 정렬
        points.sort(key=lambda x: np.sqrt(x[0]**2 + x[1]**2))
        return points
    
    def find_intersection(self, cones, d=2.5, r=0.05):
        # 주어진 원형 범위 내의 콘들을 찾는다
        points = []
        for i in range(len(cones) - 1):
            p1 = cones[i]
            p2 = cones[i + 1]
            dist = np.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
            if dist > d:
                points.append(p2)
        return points
    
    def noise_check(self, cones, noises, noise_offset=1.8):
        # 잡음이 있는 콘들을 필터링
        filtered_cones = []
        for i in range(len(cones) - 1):
            p1 = cones[i]
            p2 = cones[i + 1]
            dist = np.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
            if dist < noise_offset:
                filtered_cones.append(p2)
        return filtered_cones
    
    def linear(self, cones, offset):
        # 주어진 콘들을 기준으로 선형 모델 생성
        points = []
        length = len(cones)
        if length > 1:
            p1 = cones[0]
            p2 = cones[-1]
            line = [p1, p2]
            length = np.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
            return line, length
        return [], 0
    
    def fit_curve_ransac(self, cones, num_it, t_dis):
        # RANSAC 알고리즘으로 콘들에 대해 곡선을 피팅
        best_inlier_count = 0
        best_line = []
        for _ in range(num_it):
            sample = random.sample(cones, 2)
            (x1, y1), (x2, y2) = sample
            A = y2 - y1
            B = x1 - x2
            C = x2 * y1 - x1 * y2
            inliers = [point for point in cones if abs(A * point[0] + B * point[1] + C) < t_dis]
            if len(inliers) > best_inlier_count:
                best_inlier_count = len(inliers)
                best_line = inliers
        return best_line
    
    def distance_filter_for_left(self, cones):
        # 왼쪽 콘들에 대해 거리 필터링
        filtered = []
        for i in range(1, len(cones)):
            if np.sqrt((cones[i][0] - cones[i-1][0])**2 + (cones[i][1] - cones[i-1][1])**2) > self.min_dis:
                filtered.append(cones[i])
        return filtered
    
    def distance_filter_for_right(self, cones):
        # 오른쪽 콘들에 대해 거리 필터링
        filtered = []
        for i in range(1, len(cones)):
            if np.sqrt((cones[i][0] - cones[i-1][0])**2 + (cones[i][1] - cones[i-1][1])**2) > self.min_dis:
                filtered.append(cones[i])
        return filtered
    
    def distance_filter_for_far_point(self, cones):
        # 먼 거리에서 점들 필터링
        filtered = []
        for i in range(1, len(cones)):
            if np.sqrt((cones[i][0] - cones[i-1][0])**2 + (cones[i][1] - cones[i-1][1])**2) > self.max_dis:
                filtered.append(cones[i])
        return filtered
    
    def curve_maker_only_left(self, p1, p2, coef):
        # 왼쪽 곡선 생성
        return [p1[0] + coef * (p2[0] - p1[0]), p1[1] + coef * (p2[1] - p1[1])]
    
    def curve_maker_only_right(self, p1, p2, coef):
        # 오른쪽 곡선 생성
        return [p2[0] + coef * (p1[0] - p2[0]), p2[1] + coef * (p1[1] - p2[1])]
    
    def distance_sum(self, points):
        # 점들 간 거리 합계 계산
        dist = 0
        for i in range(len(points)-1):
            dist += np.sqrt((points[i+1][0] - points[i][0])**2 + (points[i+1][1] - points[i][1])**2)
        return dist
    
    def line_offset_check(self, left_cones, right_cones):
        # 선형 오프셋 확인
        x_left = [cone[0] for cone in left_cones]
        y_left = [cone[1] for cone in left_cones]
        x_right = [cone[0] for cone in right_cones]
        y_right = [cone[1] for cone in right_cones]

        left_poly = np.polyfit(x_left, y_left, 1)
        right_poly = np.polyfit(x_right, y_right, 1)

        return abs(left_poly[1] - right_poly[1])
    
    def vis_marker_array(self, yellow_cones, blue_cones, right_cones, left_cones, center_points, follow_point):
        # 마커 배열을 시각화
        marker_array = MarkerArray()
        
        def create_marker(id, color, points, scale, ns):
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = rospy.Time.now()
            marker.ns = ns
            marker.id = id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale = Vector3(*scale)
            marker.color = color
            marker.points = [Point32(x, y, 0) for x, y in points]
            return marker
        
        def create_cone_marker(id, color, points, scale, ns):
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = rospy.Time.now()
            marker.ns = ns
            marker.id = id
            marker.type = Marker.SPHERE_LIST
            marker.action = Marker.ADD
            marker.scale = Vector3(*scale)
            marker.color = color
            marker.points = [Point32(x, y, 0) for x, y in points]
            return marker

        # 기존 마커 제거
        for i in range(len(marker_array.markers)):
            marker_array.markers[i].action = Marker.DELETE
        self.marker_array_pub.publish(marker_array)
        time.sleep(0.1)
        
        # 다시 마커 추가
        id_counter = 0
        
        # Yellow cones
        yellow_marker = create_cone_marker(id_counter, ColorRGBA(1.0, 1.0, 0.0, 1.0), yellow_cones, [0.1, 0.1, 0.1], "yellow_cones")
        marker_array.markers.append(yellow_marker)
        id_counter += 1
        
        # Blue cones
        blue_marker = create_cone_marker(id_counter, ColorRGBA(0.0, 0.0, 1.0, 1.0), blue_cones, [0.1, 0.1, 0.1], "blue_cones")
        marker_array.markers.append(blue_marker)
        id_counter += 1
        
        # Right cones
        right_marker = create_marker(id_counter, ColorRGBA(1.0, 0.0, 0.0, 1.0), right_cones, [0.05, 0.05, 0.05], "right_cones")
        marker_array.markers.append(right_marker)
        id_counter += 1
        
        # Left cones
        left_marker = create_marker(id_counter, ColorRGBA(0.0, 1.0, 0.0, 1.0), left_cones, [0.05, 0.05, 0.05], "left_cones")
        marker_array.markers.append(left_marker)
        id_counter += 1
        
        # Center points
        center_marker = create_marker(id_counter, ColorRGBA(1.0, 0.0, 1.0, 1.0), center_points, [0.1, 0.1, 0.1], "center_points")
        marker_array.markers.append(center_marker)
        id_counter += 1
        
        # Follow point
        follow_marker = create_marker(id_counter, ColorRGBA(0.0, 1.0, 1.0, 1.0), [follow_point], [0.2, 0.2, 0.2], "follow_point")
        marker_array.markers.append(follow_marker)
        
        self.marker_array_pub.publish(marker_array)
    
    def cone_safety_check(self, cones):
        # 콘들의 안전성 검사
        if len(cones) < 5:
            return False
        return True
import heapq
import math
import random
import matplotlib.pyplot as plt

class PathPlanner:
    def __init__(self, start, obstacles, safe_distance, search_radius, goal=None):
        self.start = start
        self.goal = goal  # 목표 지점은 이제 직접 입력받습니다.
        self.obstacles = obstacles  # 장애물 리스트는 2중 리스트로 변경
        self.safe_distance = safe_distance
        self.search_radius = search_radius
    
    def distance(self, p1, p2):
        if not isinstance(p1, list) or not isinstance(p2, list):
            raise TypeError(f"Expected lists, got {type(p1)} and {type(p2)}")
        return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)
    
    def is_safe(self, point):
        for obs in self.obstacles:
            if self.distance(point, obs) < self.safe_distance:
                return False
        return True
    
    def get_neighbors(self, point):
        x, y = point
        step_size = 0.5  # Smaller step size for more accurate pathfinding
        directions = [
            [step_size, 0], [-step_size, 0], [0, step_size], [0, -step_size],
            [step_size, step_size], [-step_size, -step_size], [step_size, -step_size], [-step_size, step_size]
        ]
        return [[x + dx, y + dy] for dx, dy in directions]
    
    def a_star(self):
        if self.goal is None:
            raise ValueError("목표 지점(goal)이 설정되지 않았습니다.")
        
        open_set = []
        heapq.heappush(open_set, (0, self.start))
        came_from = {}
        g_score = {tuple(self.start): 0}
        f_score = {tuple(self.start): self.distance(self.start, self.goal)}
        
        while open_set:
            _, current = heapq.heappop(open_set)
            current = list(current)
            
            if self.distance(current, self.goal) < 0.5:  # Add a distance threshold to check goal
                path = []
                while tuple(current) in came_from:
                    path.append(current)
                    current = came_from[tuple(current)]
                path.append(self.start)
                path.reverse()  # Correct the path order
                return path, self.goal
            
            for neighbor in self.get_neighbors(current):
                if not self.is_safe(neighbor):
                    continue
                
                tentative_g_score = g_score[tuple(current)] + self.distance(current, neighbor)
                
                if tuple(neighbor) not in g_score or tentative_g_score < g_score[tuple(neighbor)]:
                    came_from[tuple(neighbor)] = current
                    g_score[tuple(neighbor)] = tentative_g_score
                    f_score[tuple(neighbor)] = tentative_g_score + self.distance(neighbor, self.goal)
                    heapq.heappush(open_set, (f_score[tuple(neighbor)], neighbor))
                    
        return [], None
    def update_obstacles(self, new_obstacles):
        self.obstacles = [point for sublist in new_obstacles for point in sublist]
    

    def update_obstacles(self, new_obstacles):
        self.obstacles = [point for sublist in new_obstacles for point in sublist]
    
# 노드 초기화
if __name__ == '__main__':
    rospy.init_node('path_planner', anonymous=True)
    PathPlanner()
    rospy.spin()
