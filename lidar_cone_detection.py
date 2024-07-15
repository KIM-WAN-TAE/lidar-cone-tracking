#!/usr/bin/env python
# -- coding: utf-8 --

import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray

class ConeDetection:
    def __init__(self):
        # PointCloud2 메시지를 구독하고 콜백 함수 등록
        self.lidar_sub = rospy.Subscriber('object3D', PointCloud2, self.callback, queue_size=1)
        # 수정된 PointCloud2 메시지를 발행
        self.cone_pub = rospy.Publisher('cone', PointCloud2, queue_size=1)
        # Marker 메시지를 발행하여 RViz에서 시각화
        self.marker_pub = rospy.Publisher('cone_markers', MarkerArray, queue_size=1)
        
        self.cone_max_length = 0.4  # m 단위 콘 폭 0.37 높이 0.7
        self.cone_max_height = 0.7
        self.z_min = 0.0  # z 높이 범위의 최소 값
        self.z_max = 1.0  # z 높이 범위의 최대 값

    def callback(self, input_rosmsg):
        # PointCloud2 메시지의 포인트들을 리스트로 변환
        points = list(point_cloud2.read_points(input_rosmsg, field_names=("x", "y", "z", "intensity"), skip_nans=True))
        
        cone_centers = []
        markers = MarkerArray()
        marker_id = 0

        for point in points:
            x, y, z, intensity = point
            
            # z 높이 범위를 기준으로 필터링
            if self.z_min <= z <= self.z_max:
                # intensity 값을 기준으로 색상 구분
                if 0.0 <= intensity < 0.5:
                    z = 1.0  # 노란색 콘
                    color = (1.0, 1.0, 0.0)  # 노란색
                elif 0.5 <= intensity <= 1.0:
                    z = 2.0  # 파란색 콘
                    color = (0.0, 0.0, 1.0)  # 파란색
                else:
                    continue  # intensity 범위를 벗어난 포인트는 무시

                cone_centers.append([x, y, z])

        # PointCloud2 메시지 필드 정의
        header = input_rosmsg.header
        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        # 새 PointCloud2 메시지 생성
        new_point_cloud = point_cloud2.create_cloud(header, fields, cone_centers)
        self.cone_pub.publish(new_point_cloud)

        # 콘의 시각화 마커 생성
        for center in cone_centers:
            x, y, z = center
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = rospy.Time.now()
            marker.ns = 'cones'
            marker.id = marker_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.2  # 구의 크기
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            marker.color.r = color[0]
            marker.color.g = color[1]
            marker.color.b = color[2]
            marker.color.a = 1.0  # 불투명도

            markers.markers.append(marker)
            marker_id += 1

        self.marker_pub.publish(markers)
        print("콘의 개수: ", len(cone_centers))

def main():
    rospy.init_node('cone_detection', anonymous=True)
    Cone = ConeDetection()
    rospy.spin()

if __name__ == '__main__':
    main()
