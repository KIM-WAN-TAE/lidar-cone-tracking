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
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Point32, Point, Vector3
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Int16, Float32
from macaron_6.msg import erp_read
import heapq
import math

class MissionTracking:
    def __init__(self):
        rospy.init_node('mission_tracking_node')

        # 기본 파라미터 설정
        self.raw = [] 
        self.offset = 3  # 도로 폭 (미터)
        self.center_offset = 1.5  # center 이격 거리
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
        self.ex_center_offset = 1.9  # 대체 center 이격 거리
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
        self.raw = []
        
        min_dis = float('inf')
        cnt_l = 0
        cnt_r = 0

        for point in input_rosmsg.points:
            self.raw.append([point.x, point.y])   
            dis = np.sqrt(point.x**2 + point.y**2)

            if 0.2 < point.x < 10 and -2.5 < point.y < -0.2:  # 파란 콘
                blue_cones.append([point.x, point.y])
                cnt_r += 1
                min_dis = min(min_dis, dis)
                
            elif 0.2 < point.x < 10 and 0.2 < point.y < 2.5:  # 노란 콘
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

        left_line = [left_cones[0]] if left_cones else []
        right_line = [right_cones[0]] if right_cones else []

        def find_closest_point(current_point, points):
            min_dist = float('inf')
            closest_point = None
            for point in points:
                dist = np.sqrt((current_point[0] - point[0])**2 + (current_point[1] - point[1])**2)
                if dist < min_dist:
                    min_dist = dist
                    closest_point = point

            if min_dist < 2.4:
                return closest_point
            else:
                return None

        current_left = left_cones[0] if left_cones else None
        current_right = right_cones[0] if right_cones else None

        if left_cones:
            while len(left_cones) > 1:
                next_left = find_closest_point(current_left, left_cones[1:])
                if next_left is None:
                    break
                left_line.append(next_left)
                current_left = next_left
                left_cones.remove(current_left)  # Remove the used point from the list

        if right_cones:
            while len(right_cones) > 1:
                next_right = find_closest_point(current_right, right_cones[1:])
                if next_right is None:
                    break
                right_line.append(next_right)
                current_right = next_right
                right_cones.remove(current_right)  # Remove the used point from the list

        
        center_points = []
        center_points.append([0,0])
        print(f"left_line_length:{len(left_line)}")
        print(f"right_line_length:{len(right_line)}")
        if len(left_line) >= 2 and len(right_line) >= 2:
            min_length = min(len(left_line), len(right_line))
            for i in range(min_length):
                center_x = (left_line[i][0] + right_line[i][0]) / 2
                center_y = (left_line[i][1] + right_line[i][1]) / 2
                center_points.append([center_x, center_y])
        
        elif len(left_line) > 1:

            # Use the first two points to calculate the perpendicular offset
            p1 = np.array(left_line[0])
            p2 = np.array(left_line[1])

            # Calculate direction vector from p1 to p2
            direction = p2 - p1
            length = np.linalg.norm(direction)

            # Normalize the direction vector
            direction /= length

            # Calculate the perpendicular vector
            perpendicular_direction = np.array([-direction[1], direction[0]])

            for point in left_line:
                center_x = point[0] - self.center_offset * perpendicular_direction[0]
                center_y = point[1] - self.center_offset * perpendicular_direction[1]
                center_points.append([center_x, center_y])
        
        elif len(right_line) > 1:
            # Use the first two points to calculate the perpendicular offset
            p1 = np.array(right_line[0])
            p2 = np.array(right_line[1])

            # Calculate direction vector from p1 to p2
            direction = p2 - p1
            length = np.linalg.norm(direction)

            # Normalize the direction vector
            direction /= length

            # Calculate the perpendicular vector
            perpendicular_direction = np.array([-direction[1], direction[0]])

            for point in right_line:
                center_x = point[0] + self.center_offset * perpendicular_direction[0]
                center_y = point[1] + self.center_offset * perpendicular_direction[1]
                center_points.append([center_x, center_y])
        else:
            # center_points.append([0, 0])
            pass

        # 거리 임계값 설정 (예: 10)
        distance_threshold = 2

        def calculate_distance(point1, point2):
            return math.sqrt((point2[0] - point1[0]) ** 2 + (point2[1] - point1[1]) ** 2)

        def extend_line(points):
            if len(points) < 2:
                return points
            
            # 마지막 두 점을 사용하여 기울기를 계산
            x1, y1 = points[-2]
            x2, y2 = points[-1]
            slope = (y2 - y1) / (x2 - x1) if x2 != x1 else float('inf')
            
            # 기울기 연장선 계산 (임의의 길이 10)
            extension_length = 1
            if slope != float('inf'):
                new_x = x2 + extension_length
                new_y = y2 + slope * extension_length
            else:
                new_x = x2
                new_y = y2 + extension_length
            
            points.append([new_x, new_y])
            return points

        # center_points의 시작점과 끝점 거리 계산
        if len(center_points) > 1:
            start_point = center_points[0]
            end_point = center_points[-1]
            distance = calculate_distance(start_point, end_point)
            
            if distance < distance_threshold:
                center_points = extend_line(center_points)
        
        # Visualization using MarkerArray
        marker_array = MarkerArray()
        marker_id = 0

        # Create marker for left line
        left_marker = Marker()
        left_marker.header.frame_id = "velodyne"
        left_marker.type = Marker.LINE_STRIP
        left_marker.action = Marker.ADD
        left_marker.pose.orientation.w = 1.0
        left_marker.scale.x = 0.1  # Line width
        left_marker.color.r = 1.0
        left_marker.color.a = 1.0
        left_marker.id = marker_id
        marker_id += 1

        for point in left_line:
            p = Point()
            p.x = point[0]
            p.y = point[1]
            p.z = 0
            left_marker.points.append(p)

        marker_array.markers.append(left_marker)

        # Create marker for right line
        right_marker = Marker()
        right_marker.header.frame_id = "velodyne"
        right_marker.type = Marker.LINE_STRIP
        right_marker.action = Marker.ADD
        right_marker.pose.orientation.w = 1.0
        right_marker.scale.x = 0.1  # Line width
        right_marker.color.b = 1.0
        right_marker.color.a = 1.0
        right_marker.id = marker_id
        marker_id += 1

        for point in right_line:
            p = Point()
            p.x = point[0]
            p.y = point[1]
            p.z = 0
            right_marker.points.append(p)

        marker_array.markers.append(right_marker)

        # Create marker for center line
        center_marker = Marker()
        center_marker.header.frame_id = "velodyne"
        center_marker.type = Marker.LINE_STRIP
        center_marker.action = Marker.ADD
        center_marker.pose.orientation.w = 1.0
        center_marker.scale.x = 0.1  # Line width
        center_marker.color.g = 1.0
        center_marker.color.a = 1.0
        center_marker.id = marker_id
        marker_id += 1

        for point in center_points:
            p = Point()
            p.x = point[0]
            p.y = point[1]
            p.z = 0
            center_marker.points.append(p)

        marker_array.markers.append(center_marker)

        # Publish the marker array
        self.marker_array_pub.publish(marker_array)

        end_time = time.time()
        #rospy.loginfo(f'Processing time: {end_time - start_time:.3f} seconds')

if __name__ == '__main__':
    try:
        MissionTracking()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
