#!/usr/bin/env python3
"""ROS 1 adapter for cone boundary fitting and RViz visualization."""

import rospy
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Point, Vector3
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

from track_geometry import centerline, fit_boundary


class MissionTracking:
    def __init__(self):
        rospy.init_node("mission_tracking_node")
        self.half_width = rospy.get_param("~half_width", 1.5)
        self.look_distance = rospy.get_param("~look_distance", 1.5)
        self.marker_array_pub = rospy.Publisher(
            "/marker_array", MarkerArray, queue_size=1
        )
        self.subscriber = rospy.Subscriber(
            "/cone", PointCloud, self.point_callback, queue_size=1
        )

    def point_callback(self, cloud):
        points = [(p.x, p.y) for p in cloud.points if 0.2 < p.x < 5.0]
        left = [(x, y) for x, y in points if 0.2 < y < 3.0]
        right = [(x, y) for x, y in points if -3.0 < y < -0.2]
        left_fit, right_fit = fit_boundary(left), fit_boundary(right)
        path = centerline(left_fit, right_fit, self.half_width)
        target = next(
            (p for p in path if p[0] >= self.look_distance), path[-1] if path else None
        )
        self.frame = cloud.header.frame_id or "base_link"
        self.vis_marker_array(left, right, right_fit, left_fit, path, target)

    def vis_marker_array(
        self,
        yellow_cones,
        blue_cones,
        right_cones,
        left_cones,
        center_points,
        follow_point,
    ):
        layers = (
            ("yellow_cones", yellow_cones, (1, 0.8, 0), Marker.SPHERE_LIST, 0.10),
            ("blue_cones", blue_cones, (0, 0.4, 1), Marker.SPHERE_LIST, 0.10),
            ("right_cones", right_cones, (1, 0, 0), Marker.LINE_STRIP, 0.05),
            ("left_cones", left_cones, (0, 1, 0), Marker.LINE_STRIP, 0.05),
            ("center_points", center_points, (1, 0, 1), Marker.LINE_STRIP, 0.10),
            (
                "follow_point",
                [follow_point] if follow_point else [],
                (0, 1, 1),
                Marker.SPHERE_LIST,
                0.20,
            ),
        )
        markers = MarkerArray()
        stamp = rospy.Time.now()
        for i, (name, points, rgb, kind, size) in enumerate(layers):
            marker = Marker()
            marker.header.frame_id = self.frame
            marker.header.stamp = stamp
            marker.ns, marker.id, marker.type = name, i, kind
            marker.action = Marker.ADD if points else Marker.DELETE
            marker.pose.orientation.w = 1.0
            marker.color = ColorRGBA(*rgb, 1.0)
            marker.scale = Vector3(size, size, size)
            marker.points = [Point(x, y, 0) for x, y in points]
            markers.markers.append(marker)
        self.marker_array_pub.publish(markers)


if __name__ == "__main__":
    MissionTracking()
    rospy.spin()
