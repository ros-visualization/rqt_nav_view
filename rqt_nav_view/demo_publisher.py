# Software License Agreement (BSD License)
#
# Copyright (c) 2026, Honu Robotics.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
Demo publisher that feeds rqt_nav_view with the topics it can display.

It publishes, all in the ``map`` frame (so no TF is required):

* ``/map``             nav_msgs/OccupancyGrid    (latched / transient local)
* ``/plan``            nav_msgs/Path
* ``/robot_footprint`` geometry_msgs/PolygonStamped

Run it, then open rqt and add the "Navigation Viewer" plugin (or run the
``rqt_nav_view`` executable). The map shows up automatically; drag the ``/plan``
and ``/robot_footprint`` topics onto the view, or add them via the gear icon.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path

FRAME_ID = 'map'
RESOLUTION = 0.05  # metres / cell
WIDTH = 200        # cells
HEIGHT = 200       # cells


class DemoPublisher(Node):

    def __init__(self):
        super().__init__('rqt_nav_view_demo_publisher')

        # The map is latched: transient-local + keep-last so a viewer that
        # subscribes late still receives it. This matches rqt_nav_view's QoS.
        map_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self._path_pub = self.create_publisher(Path, '/plan', 10)
        self._poly_pub = self.create_publisher(PolygonStamped, '/robot_footprint', 10)

        # Publish the (static) map once; the latched QoS keeps it available.
        self._map_pub.publish(self._make_map())
        self.get_logger().info('Published latched /map (%dx%d @ %.2f m/cell)'
                               % (WIDTH, HEIGHT, RESOLUTION))

        # Path and polygon are republished so they keep showing up and the
        # footprint can move along the path.
        self._t = 0.0
        self.create_timer(0.1, self._tick)
        self.get_logger().info('Publishing /plan and /robot_footprint at 10 Hz')

    def _make_map(self):
        msg = OccupancyGrid()
        msg.header.frame_id = FRAME_ID
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = RESOLUTION
        msg.info.width = WIDTH
        msg.info.height = HEIGHT
        # Centre the map on the origin so the path/footprint sit on top of it.
        msg.info.origin.position.x = -(WIDTH * RESOLUTION) / 2.0
        msg.info.origin.position.y = -(HEIGHT * RESOLUTION) / 2.0
        msg.info.origin.orientation.w = 1.0

        data = [0] * (WIDTH * HEIGHT)
        # Walls around the border (occupied = 100).
        for x in range(WIDTH):
            data[x] = 100
            data[(HEIGHT - 1) * WIDTH + x] = 100
        for y in range(HEIGHT):
            data[y * WIDTH] = 100
            data[y * WIDTH + (WIDTH - 1)] = 100
        # A block obstacle and a patch of unknown (-1) for variety.
        for y in range(60, 100):
            for x in range(80, 120):
                data[y * WIDTH + x] = 100
        for y in range(140, 170):
            for x in range(30, 70):
                data[y * WIDTH + x] = -1
        msg.data = data
        return msg

    def _tick(self):
        now = self.get_clock().now().to_msg()
        self._t += 0.1

        # A sinusoidal path across the map.
        path = Path()
        path.header.frame_id = FRAME_ID
        path.header.stamp = now
        for i in range(100):
            x = -4.0 + i * 0.08
            y = 1.5 * math.sin(x)
            pose = PoseStamped()
            pose.header.frame_id = FRAME_ID
            pose.header.stamp = now
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self._path_pub.publish(path)

        # A square footprint sliding back and forth along the path.
        cx = 3.0 * math.sin(self._t * 0.2)
        cy = 1.5 * math.sin(cx)
        poly = PolygonStamped()
        poly.header.frame_id = FRAME_ID
        poly.header.stamp = now
        for dx, dy in ((-0.3, -0.3), (0.3, -0.3), (0.3, 0.3), (-0.3, 0.3)):
            poly.polygon.points.append(
                Point32(x=float(cx + dx), y=float(cy + dy), z=0.0))
        self._poly_pub.publish(poly)


def main(args=None):
    rclpy.init(args=args)
    node = DemoPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
