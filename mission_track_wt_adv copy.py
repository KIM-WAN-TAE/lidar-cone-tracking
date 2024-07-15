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
from scipy.spatial.distance import cdist
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Point32, Point, Vector3
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Int16, Float32
from macaron_6.msg import erp_read
import heapq

class Mission_Tracking:
    def __init__(self):
        rospy.init_node('mission_tracking_node')

        self.raw = [] 
        # 도로 폭m
        self.offset = 3
        # center 이격거리
        self.center_offset = 1.2
        # noise 허용할 거리
        self.noise_offset = 1.8
        # 추종하고 싶은 거리m
        self.look_distance = 1.5
        # 보정치
        self.coefficient = 1.0
        # distance_filter 에서 사용, 콘 간 최소, 최대 이격 가능 거리
        self.min_dis = 1
        self.max_dis = 5

        # ransac 반복 횟수, 임계 거리
        self.ransac_num_iter = 100
        self.ransac_dis = 0.3

        # callback 함수 -> 감지 상태 나타내는 변수
        self.detect_flag = False
        self.out_point_dis = []
        self.out_point_ransac = []
        self.append_noise = []
        self.check_num = 3
        self.ex_center_offset = 1.5 
        self.ex_follow_point = [2, 0]

        #필터 키고 끄기
        self.distance_filter_flag= False
        self.distance_filter_left_flag = True
        self.distance_filter_right_flag = True

        self.out_point_dis = []
    
        # 란삭 반복 횟수, 임계 거리
        self.num_it = 100
        self.t_dis = 0.3

        self.line_offset = 0.3
        self.triangle_center_points = []
        self.marker_array_pub = rospy.Publisher('/marker_array', MarkerArray, queue_size=1)
        rospy.Subscriber('/cone', PointCloud, self.point_callback)
        
    def point_callback(self, input_rosmsg):
        start_time = time.time()
        blue_cones = []
        yellow_cones = []
        noises = []
        self.raw = []
        
        # 충돌 데이터 
        collision_check = "Middle"
        
        # 수신된 포인트 클라우드 메시지에서 각 포인트 위치 및 색상 정보 기반으로 노란색, 파란색, 노이즈 분류
        # 충돌 감지: 특정 범위 내에서 최단 거리의 콘을 기반으로 충돌 여부를 확인
        
        min_dis = 100000
        cnt_l = 0
        cnt_r = 0
        
        for point in input_rosmsg.points:
            self.raw.append([point.x, point.y])   
            dis = (point.x**2 + point.y**2)**0.5
            #1 case: 파란 콘 인지
            if  0.2 < point.x < 4 and -4.0 < point.y < -0.2:
                blue_cones.append([point.x, point.y])
                cnt_r += 1
                # roi 설정
                collision_check = "Right"
                min_dis = dis
            
            #2 case: 노란 콘 인지 
            elif 0.2 < point.x < 4 and 0.2 < point.y < 4.0:    
                yellow_cones.append([point.x, point.y])
                cnt_l += 1
                #roi 설정
                collision_check = "Left"
                min_dis = dis
            #3.noise 인지     
            else:
                # noises.append([point.x, point.y])
                # if  0.2 < point.x < 2 and -2.0 < point.y < -0.1 and dis < min_dis:
                #     collision_check = "Right"
                #     min_dis = dis
                # if 0.2 < point.x < 2 and 0.1 < point.y < 2.0 and dis < min_dis:
                #     collision_check = "Left"
                #     min_dis = dis
                pass
        
        print('.......................')
        print(f"left_cones : {cnt_l}")
        print(f"right_cones : {cnt_r}")
        real_noise = copy.deepcopy(noises)
        
        # 코드 구현 단계
        #1. 색깔 -> 위치로 전환
        #2. 콘 데이터 정렬: 노란색 콘과 파란색 콘을 x 좌표 기준으로 정렬
        #3. 경로 시작점 추가: 경로 시작점을 각 콘 리스트에 추가
        #4. 노이즈 필터링: 콘 데이터에서 노이즈를 제거
        #5. 왼쪽 콘 리스트에는 로봇의 중심에서 offset / 2만큼 왼쪽에 위치한 점을 추가하여 left_cones의 빈 공간을 보정
        #6. 오른쪽 콘 리스트에는 로봇의 중심에서 offset / 2만큼 오른쪽에 위치한 점을 추가하여 right_cones의 빈 공간을 보정
        
        left_cones = yellow_cones
        right_cones = blue_cones

        # x좌표 기준 정렬
        left_cones.sort(key=lambda x: x[0])
        right_cones.sort(key=lambda x: x[0])

        # 경로 생성 전에 매끄러운 곡선을 위해 라이다 원점로부터 y축으로 일정 간격 띄운 점 삽입
        left_cones.insert(0, [0, self.offset / 2])
        right_cones.insert(0, [0, -1 * self.offset / 2])
        
        cone_to_print_l = copy.deepcopy(yellow_cones)
        cone_to_print_r = copy.deepcopy(blue_cones)

        left_cones = self.noise_check(left_cones, noises, noise_offset = 1.8)
        right_cones = self.noise_check(right_cones, noises, noise_offset = 1.8)
        final_left_cones = []
        final_right_cones = []

        # 단계
        # 1. 검출 상태 확인: 노란색 또는 파란색 콘이 충분히 검출되지 않으면 detect_flag를 False로 설정하고, 
        #                   그렇지 않으면 True로 설정.
        # 2. 경로 필터링 및 곡선 피팅: 검출된 콘 데이터를 거리 기반 필터링 및 RANSAC을 통해 
        #                             노이즈를 제거하고 최종 경로를 생성
        # 3. 중심 경로 생성: 좌우 콘을 기반으로 중심 경로를 생성
        # 4. 경로 길이 및 곡률 계산: 중심 경로의 길이와 곡률을 계산
        # 5. 추종점 선택: 생성된 경로에서 추종점을 선택


        # 케이스1: 검출이 되지 않았을 경우
        if len(left_cones) <  self.check_num or len(right_cones) < self.check_num:
            self.detect_flag = False
            follow_point = self.ex_follow_point
        else:
            self.detect_flag = True

        # 케이스 2: 검출이 된 경우
        if len(left_cones) >= self.check_num and len(right_cones) >= self.check_num:
            # 거리, ransac 으로 노이즈 제거
            # print('..............................................')
            # print(left_cones)
            # print(right_cones)
            final_left_cones = self.distance_filter_for_far_point(
                self.fit_curve_ransac(self.distance_filter_for_left(left_cones), self.num_it, self.t_dis))
            final_right_cones = self.distance_filter_for_far_point(
                self.fit_curve_ransac(self.distance_filter_for_right(right_cones), self.num_it, self.t_dis))
            # print("..............................................")
            # print(final_left_cones)
            # print(final_right_cones)
        # curve_ = 0.0

        #검출이 됐을 경우 추종점 구하기
        center_points = []
        selected_points = []
        triangle_points = []
        if self.detect_flag==True:
            #선분화
            right_line,right_line_len=self.linear(final_right_cones, self.line_offset)
            left_line,left_line_len=self.linear(final_left_cones, self.line_offset)
            
            final_left_cones=self.distance_sort(final_left_cones)
            final_right_cones=self.distance_sort(final_right_cones)
            
            # 초기에 매끄러운 곡선을 위해 추가한 insert 값 제거
            final_left_cones = final_left_cones[1:]
            final_right_cones = final_right_cones[1:]
            print("..............................................")
            print(final_left_cones)
            print(final_right_cones)
            
            if len(final_left_cones) > 0 and len(final_right_cones) > 0: 
                center_offset = round(self.line_offset_check(left_cones=final_left_cones, right_cones=final_right_cones)/2,1)
                if center_offset > 2 or center_offset < 1:
                    center_offset = self.ex_center_offset
                center_offset = self.ex_center_offset
                print(center_offset)
                #중점 라인 생성
                if right_line_len > left_line_len:    
                    print("dot_maker_left")
                    center_points, center_line_len = self.dot_maker_only_left(final_left_cones,right_line,center_offset)
                else:
                    print("dot_maker_right")
                    center_points, center_line_len = self.dot_maker_only_right(left_line,final_right_cones,center_offset)

                #중점 라인의 길이
                path_len = self.distance_sum(center_points)
                print("path_len: ", path_len)

                #중점 라인의 곡률
                center_points = self.distance_sort(center_points)

                right_curve_ = self.find_intersection(final_right_cones, d = 2.5, r=0.05)
                left_curve_ = self.find_intersection(final_left_cones, d = 2.5, r=0.05)

                print(f"right_curve : {right_curve_}")
                print(f"left_curve : {left_curve_}")
                curve_ = self.find_intersection(center_points, d = 2.5, r=0.05)
                # print(curve_)

                if right_curve_ == -1 or left_curve_ == -1:
                    selected_points = self.distance_sort(self.raw)
                    triangle_points = np.array(selected_points)

                    # Calculate the centroid of the triangle points
                    self.triangle_center_points.append(np.mean(triangle_points, axis=0).tolist())
                    
                    if len(self.triangle_center_points) == 3:
                        # center_points, center_line_len=self.linear(self.triangle_center_points, self.line_offset)
                        for i in range(len(self.triangle_center_points) - 1):
                            start_point = self.triangle_center_points[i]
                            end_point = self.triangle_center_points[i + 1]
                            length = np.linalg.norm(np.array(end_point) - np.array(start_point))
                            num_segments = int(length / self.line_offset)
                            for j in range(num_segments):
                                t = j / num_segments
                                center_points.append([
                                    (1 - t) * start_point[0] + t * end_point[0],
                                    (1 - t) * start_point[1] + t * end_point[1]
                                ])
                        print(f"1{center_points}")
                        self.triangle_center_points = []
                    else:
                        center_points = self.triangle_center_points
                        print(f"2{center_points}")

    
                    follow_point = center_points[-1]
                                
        
                else:
                    if center_points is not None:
                        #추종하고자 하는 거리 ???
                        if path_len > 1.5:
                            for p in center_points:
                                if (p[0]**2+p[1]**2)**0.5 >= self.look_distance:
                                    follow_point = p
                                    break
                        else:
                            print(center_points)
                            follow_point = center_points[-1]
                            print("short path: ", path_len)
                    else:
                        follow_point = self.ex_follow_point

                print("follow_point : ",follow_point)
                #가시화 마커 만드는 구간
                self.vis_marker_array(cone_to_print_r,cone_to_print_l,final_right_cones,final_left_cones,center_points, follow_point)
                print("elapsed time : ", time.time() - start_time)
                
            elif len(final_left_cones) > 0:
                center_points = [2, -2]
                follow_point = center_points[-1]
                self.vis_marker_array(cone_to_print_r,cone_to_print_l,final_right_cones,final_left_cones,center_points, follow_point)
            elif len(final_right_cones) > 0:
                center_points = [2, 2]
                follow_point = center_points[-1]
                self.vis_marker_array(cone_to_print_r,cone_to_print_l,final_right_cones,final_left_cones,center_points, follow_point)
            else:
                center_points = [2, 0]
                follow_point = center_points[-1]
                self.vis_marker_array(cone_to_print_r,cone_to_print_l,final_right_cones,final_left_cones,center_points, follow_point)

            


        
    def noise_check(self, cones, noises, noise_offset = 1.8):
        cone = []
        for point in cones:
            if not any(np.linalg.norm(np.array(point) - np.array(noise)) < noise_offset for noise in noises):
                cone.append(point)
        return cone

    def distance_sort(self, point):
        if len(point) < 2:
            return point
        point.sort(key=lambda x: (x[0]**2 + x[1]**2)**0.5)
        return point

    def distance_filter_for_far_point(self, cones):
        final_cones = []
        if not cones:
            return final_cones
        prev = cones[0]
        final_cones.append(prev)
        for current in cones[1:]:
            dist = np.linalg.norm(np.array(current) - np.array(prev))
            if dist < self.max_dis:
                final_cones.append(current)
                prev = current
        return final_cones

    def fit_curve_ransac(self, cones, num_iterations=100, distance_threshold=0.3):
        best_fit = []
        max_inliers = 0
        if len(cones) < 2:
            return best_fit
        for _ in range(num_iterations):
            sample_points = random.sample(cones, 2)
            line_fit = np.polyfit([p[0] for p in sample_points], [p[1] for p in sample_points], 1)
            inliers = []
            for point in cones:
                distance = abs(line_fit[0] * point[0] + line_fit[1] - point[1]) / math.sqrt(line_fit[0]**2 + 1)
                if distance < distance_threshold:
                    inliers.append(point)
            if len(inliers) > max_inliers:
                max_inliers = len(inliers)
                best_fit = inliers
        return best_fit

    def distance_filter_for_left(self, left_cones):
        if not self.distance_filter_left_flag:
            return left_cones
        return [cone for i, cone in enumerate(left_cones) if i == 0 or np.linalg.norm(np.array(cone) - np.array(left_cones[i-1])) > self.min_dis]

    def distance_filter_for_right(self, right_cones):
        if not self.distance_filter_right_flag:
            return right_cones
        return [cone for i, cone in enumerate(right_cones) if i == 0 or np.linalg.norm(np.array(cone) - np.array(right_cones[i-1])) > self.min_dis]

    def linear(self, points, line_offset):
        if not points:
            return [], 0.0
        lines = []
        total_length = 0.0
        for i in range(len(points) - 1):
            start_point = points[i]
            end_point = points[i + 1]
            length = np.linalg.norm(np.array(end_point) - np.array(start_point))
            total_length += length
            num_segments = int(length / line_offset)
            for j in range(num_segments):
                t = j / num_segments
                lines.append([
                    (1 - t) * start_point[0] + t * end_point[0],
                    (1 - t) * start_point[1] + t * end_point[1]
                ])
        return lines, total_length

    def dot_maker_only_left(self, left_cones, right_line, center_offset):
        center_points = []
        center_line_len = 0.0
        for left in left_cones:
            # 유클라디안 거리 계산
            right = min(right_line, key=lambda x: np.linalg.norm(np.array(left) - np.array(x)))
            center = [(left[0] + right[0]) / 2, (left[1] + right[1]) / 2]
            center_line_len += np.linalg.norm(np.array(center) - np.array(center_points[-1])) if center_points else 0.0
            center_points.append(center)
        return center_points, center_line_len

    def dot_maker_only_right(self, left_line, right_cones, center_offset):
        center_points = []
        center_line_len = 0.0
        for right in right_cones:
            left = min(left_line, key=lambda x: np.linalg.norm(np.array(right) - np.array(x)))
            center = [(left[0] + right[0]) / 2, (left[1] + right[1]) / 2]
            center_line_len += np.linalg.norm(np.array(center) - np.array(center_points[-1])) if center_points else 0.0
            center_points.append(center)
        return center_points, center_line_len

    def dot_maker(self, left_cones, right_cones, center_offset):
        center_points = []
        center_line_len = 0.0
        for left in left_cones:
            # 유클라디안 거리 계산
            right = min(right_cones, key=lambda x: np.linalg.norm(np.array(left) - np.array(x)))
            center = [(left[0] + right[0]) / 2, (left[1] + right[1]) / 2]
            center_line_len += np.linalg.norm(np.array(center) - np.array(center_points[-1])) if center_points else 0.0
            center_points.append(center)
        return center_points, center_line_len

    def line_offset_check(self, left_cones, right_cones):
        distances = []
        for left, right in zip(left_cones, right_cones):
            distances.append(np.linalg.norm(np.array(left) - np.array(right)))
        return np.mean(distances)

    def find_intersection(self, points, d=2.5, r=0.05):
        if len(points) < 2:
            return -1.0
        x = [p[0] for p in points]
        y = [p[1] for p in points]
        m = len(x)
        # Ensure that m > k
        k = 3
        if m <= k:
            k = m - 1
            if k < 1:
                print(10000000000000000000000000000)
                return -1.0 # If there are not enough points to form a spline, return 0.0
        try:
            tck, u = interp.splprep([x, y], s=0, k=k)
            unew = np.arange(0, 1.01, 0.01)
            out = interp.splev(unew, tck)
            dx = np.gradient(out[0])
            dy = np.gradient(out[1])
            curvature = np.abs(dx * np.gradient(dy) - dy * np.gradient(dx)) / (dx**2 + dy**2)**1.5
            # return np.mean(curvature[curvature < r])
            return np.mean(curvature)
        except Exception as e:
            print(f"Exception in find_intersection: {e}")
            return 0.0
        

    def distance_sum(self, points):
        return sum(np.linalg.norm(np.array(points[i]) - np.array(points[i - 1])) for i in range(1, len(points)))
    

    def vis_marker_array(self, cone_r, cone_l, f_r_cone, f_l_cone, center_points, follow_point):
        marker_array = MarkerArray()

        # Helper function to create a marker
        def create_marker(marker_id, points, color, scale=0.2, marker_type=Marker.SPHERE_LIST):
            marker = Marker()
            marker.header.frame_id = "velodyne"
            marker.header.stamp = rospy.Time.now()
            marker.ns = "cones"
            marker.id = marker_id
            marker.type = marker_type
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = scale
            marker.scale.y = scale
            marker.scale.z = scale
            marker.color = color

            for point in points:
                p = Point()
                p.x = point[0]
                p.y = point[1]
                p.z = 0
                marker.points.append(p)

            return marker

        # Color definitions
        yellow_color = ColorRGBA(1.0, 1.0, 0.0, 1.0)  # Yellow
        blue_color = ColorRGBA(0.0, 0.0, 1.0, 1.0)    # Blue
        green_color = ColorRGBA(0.0, 1.0, 0.0, 1.0)   # Green for final cones
        red_color = ColorRGBA(1.0, 0.0, 0.0, 1.0)     # Red for center line
        follow_color = ColorRGBA(1.0, 0.0, 1.0, 1.0)  # Magenta for follow point

        # # Create markers for cones
        # marker_array.markers.append(create_marker(0, cone_l, yellow_color))
        # marker_array.markers.append(create_marker(1, cone_r, blue_color))
        
        # Create markers for filtered cones
        marker_array.markers.append(create_marker(2, f_l_cone, yellow_color))
        marker_array.markers.append(create_marker(3, f_r_cone, blue_color))

        # Create marker for center line
        if len(center_points) > 1:
            marker_array.markers.append(create_marker(4, center_points, red_color, scale=0.1, marker_type=Marker.LINE_STRIP))

        # Create marker for follow point
        follow_marker = Marker()
        follow_marker.header.frame_id = "velodyne"
        follow_marker.header.stamp = rospy.Time.now()
        follow_marker.ns = "follow_point"
        follow_marker.id = 5
        follow_marker.type = Marker.CUBE
        follow_marker.action = Marker.ADD
        follow_marker.pose.position.x = follow_point[0]
        follow_marker.pose.position.y = follow_point[1]
        follow_marker.pose.position.z = 0
        follow_marker.pose.orientation.w = 1.0
        follow_marker.scale.x = 0.5
        follow_marker.scale.y = 0.5
        follow_marker.scale.z = 0.5
        follow_marker.color = follow_color

        marker_array.markers.append(follow_marker)

        # Publish the marker array
        self.marker_array_pub.publish(marker_array)
        rospy.loginfo("Published marker array for visualization.")





class PathPlanner:
    def __init__(self, raw, line_offset):
        self.raw = raw
        self.line_offset = line_offset
        self.triangle_center_points = []
        self.center_points = []
        self.grid_size = 1  # 그리드의 크기

    def distance_sort(self, points):
        # 점들을 거리 기준으로 정렬하는 로직을 구현합니다.
        return points

    def detect_obstacles(self, points):
        obstacles = []
        for point in points:
            if self.is_obstacle(point):
                obstacles.append((int(point[0]), int(point[1])))
        return obstacles

    def is_obstacle(self, point):
        # point의 세 번째 값이 1이면 장애물로 간주합니다.
        return point[2] == 1

    def heuristic(self, a, b):
        # Manhattan 거리 사용
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def a_star(self, start, goal, obstacles):
        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                path.reverse()
                return path

            for dx, dy in [(0, 1), (1, 0), (0, -1), (-1, 0)]:
                neighbor = (current[0] + dx, current[1] + dy)
                if (neighbor[0] < 0 or neighbor[1] < 0) or neighbor in obstacles:
                    continue

                tentative_g_score = g_score[current] + 1
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = g_score[neighbor] + self.heuristic(neighbor, goal)
                    if neighbor not in [i[1] for i in open_set]:
                        heapq.heappush(open_set, (f_score[neighbor], neighbor))

        return []

    def plan_path(self, right_curve_, left_curve_):
        if right_curve_ == -1 or left_curve_ == -1:
            selected_points = self.distance_sort(self.raw)
            triangle_points = np.array(selected_points)

            self.triangle_center_points.append(np.mean(triangle_points, axis=0).tolist())
            
            if len(self.triangle_center_points) == 3:
                start = (int(self.triangle_center_points[0][0]), int(self.triangle_center_points[0][1]))
                goal = (int(self.triangle_center_points[2][0]), int(self.triangle_center_points[2][1]))
                obstacles = self.detect_obstacles(self.raw)
                path = self.a_star(start, goal, obstacles)

                if path:
                    for i in range(len(path) - 1):
                        start_point = path[i]
                        end_point = path[i + 1]
                        length = np.linalg.norm(np.array(end_point) - np.array(start_point))
                        num_segments = int(length / self.line_offset)
                        for j in range(num_segments):
                            t = j / num_segments
                            self.center_points.append([
                                (1 - t) * start_point[0] + t * end_point[0],
                                (1 - t) * start_point[1] + t * end_point[1]
                            ])
                    print(f"1{self.center_points}")
                else:
                    print("No path found.")

                self.triangle_center_points = []
            else:
                self.center_points = self.triangle_center_points
                print(f"2{self.center_points}")

            follow_point = self.center_points[-1]

# 사용 예시
raw_data = [[0, 0, 0], [1, 1, 0], [2, 2, 1], [3, 3, 0]]  # 예시 데이터
planner = PathPlanner(raw_data, line_offset=0.5)
planner.plan_path(right_curve_=-1, left_curve_=-1)








if __name__ == '__main__':
    mission_tracking = Mission_Tracking()
    rospy.spin()
