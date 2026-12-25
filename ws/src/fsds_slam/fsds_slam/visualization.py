"""ROS visualizations in the local SLAM frame. Every update replaces the last one."""
import math

from fs_msgs.msg import Cone
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


# Use fixed namespaces and IDs so a reset or loss of a color removes old geometry.
CONE_MARKERS = {
    Cone.BLUE: ('blue', (0.08, 0.46, 1.0), 0.32, 0.44),
    Cone.YELLOW: ('yellow', (1.0, 0.93, 0.04), 0.32, 0.44),
    Cone.ORANGE_BIG: ('big_orange', (1.0, 0.40, 0.06), 0.42, 0.60),
    Cone.ORANGE_SMALL: ('orange', (1.0, 0.40, 0.06), 0.32, 0.44),
    Cone.UNKNOWN: ('unknown', (0.72, 0.76, 0.83), 0.32, 0.44),
}


def marker(header, name, kind, rgb, size):
    result = Marker(header=header, ns=name, id=0, type=kind)
    result.pose.orientation.w = 1.0
    result.scale.x = result.scale.y = result.scale.z = size
    result.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
    return result


def point_list(header, name, points, rgb, size, kind=Marker.SPHERE_LIST):
    result = marker(header, name, kind, rgb, size)
    if len(points) < (2 if kind == Marker.LINE_STRIP else 1):
        result.action = Marker.DELETE
    else:
        result.points = points
    return result


def cone_markers(header, landmarks):
    groups = {key: [] for key in CONE_MARKERS}
    for x, y, color in landmarks:
        key = color if color in CONE_MARKERS else Cone.UNKNOWN
        groups[key].append(Point(x=x, y=y, z=CONE_MARKERS[key][3] / 2))
    markers = []
    for key, (name, rgb, width, height) in CONE_MARKERS.items():
        cones = point_list(header, name, groups[key], rgb, width, Marker.CUBE_LIST)
        cones.scale.z = height
        markers.append(cones)
    return MarkerArray(markers=markers)


def vehicle_marker(header, x, y, rotation):
    vehicle = marker(header, 'vehicle', Marker.CUBE, (0.12, 1.0, 0.03), 2.50)
    vehicle.scale.y, vehicle.scale.z = 1.40, 1.15
    vehicle.pose.position = Point(x=x, y=y, z=vehicle.scale.z / 2)
    vehicle.pose.orientation = rotation
    return vehicle


def path_message(header, stamps, trajectory):
    path = Path(header=header)
    for stamp, (x, y, yaw) in zip(stamps, trajectory, strict=True):
        sample = PoseStamped()
        sample.header.frame_id = header.frame_id
        sample.header.stamp.sec, sample.header.stamp.nanosec = divmod(stamp, 10**9)
        sample.pose.position.x, sample.pose.position.y = x, y
        sample.pose.orientation.z, sample.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        path.poses.append(sample)
    return path


def cone_overlay(header, name, pose, cones, size, height):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    points = []
    colors = []
    for dx, dy, color in cones or ():
        points.append(Point(x=x + c * dx - s * dy, y=y + s * dx + c * dy, z=height))
        _, rgb, _, _ = CONE_MARKERS.get(color, CONE_MARKERS[Cone.UNKNOWN])
        colors.append(ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0))
    overlay = point_list(header, name, points, (1.0, 1.0, 1.0), size, Marker.CUBE_LIST)
    overlay.colors = colors
    return overlay


def scan_marker(header, pose, cones):
    return cone_overlay(header, 'observations', pose, cones, 0.14, 0.44)
