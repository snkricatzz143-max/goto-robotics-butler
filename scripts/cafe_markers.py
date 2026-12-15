#!/usr/bin/env python3
import rospy
from visualization_msgs.msg import Marker, MarkerArray

def publish_cafe():
    rospy.init_node('cafe_visualizer')
    pub = rospy.Publisher('/cafe_markers', MarkerArray, queue_size=1, latch=True)
    waypoints = rospy.get_param('/butler_robot_node/waypoints', {
        'home':    {'x': 0.0, 'y': 0.0},
        'kitchen': {'x': 1.5, 'y': 1.0},
        'table1':  {'x': -1.5, 'y': 1.5},
        'table2':  {'x': -2.0, 'y': 0.0},
        'table3':  {'x': -1.5, 'y': -1.5},
    })

    markers = MarkerArray()
    colors = {
        'home':    (0.2, 0.6, 1.0),
        'kitchen': (1.0, 0.5, 0.0),
        'table1':  (0.2, 0.8, 0.3),
        'table2':  (0.2, 0.8, 0.3),
        'table3':  (0.2, 0.8, 0.3),
    }

    for idx, (name, loc) in enumerate(waypoints.items()):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = rospy.Time.now()
        m.ns = "cafe_stations"
        m.id = idx * 2
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = loc['x']
        m.pose.position.y = loc['y']
        m.pose.position.z = 0.35
        m.pose.orientation.w = 1.0
        m.scale.x = 0.6
        m.scale.y = 0.6
        m.scale.z = 0.7
        r, g, b = colors.get(name, (0.8, 0.8, 0.8))
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.9
        markers.markers.append(m)

        t = Marker()
        t.header.frame_id = "map"
        t.header.stamp = rospy.Time.now()
        t.ns = "cafe_labels"
        t.id = idx * 2 + 1
        t.type = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.position.x = loc['x']
        t.pose.position.y = loc['y']
        t.pose.position.z = 0.95
        t.pose.orientation.w = 1.0
        t.scale.z = 0.25
        t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 1.0, 1.0, 1.0
        t.text = name.upper()
        markers.markers.append(t)

    pub.publish(markers)
    rospy.loginfo("Published Cafe Tables & Stations to /cafe_markers")
    rospy.spin()

if __name__ == '__main__':
    publish_cafe()
