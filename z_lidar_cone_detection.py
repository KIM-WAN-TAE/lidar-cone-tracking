#!/usr/bin/env python3
"""Publish centroids of low clusters using the final PointCloud label channel."""

from collections import defaultdict
from statistics import mean

import rospy
from geometry_msgs.msg import Point32
from sensor_msgs.msg import PointCloud


class ConeDetection:
    def __init__(self):
        self.publisher = rospy.Publisher("cone", PointCloud, queue_size=1)
        self.subscriber = rospy.Subscriber(
            "object3D", PointCloud, self.callback, queue_size=1
        )

    def callback(self, cloud):
        if not cloud.channels or len(cloud.channels[-1].values) != len(cloud.points):
            rospy.logwarn_throttle(5, "Expected one cluster label per point")
            return
        clusters = defaultdict(list)
        for label, point in zip(cloud.channels[-1].values, cloud.points):
            clusters[label].append(point)
        cones = PointCloud(header=cloud.header)
        for points in clusters.values():
            heights = [p.z for p in points]
            if max(heights) - min(heights) < 1.0:
                cones.points.append(
                    Point32(mean(p.x for p in points), mean(p.y for p in points), 0.01)
                )
        self.publisher.publish(cones)


if __name__ == "__main__":
    rospy.init_node("z_lidar_cone_detection")
    ConeDetection()
    rospy.spin()
