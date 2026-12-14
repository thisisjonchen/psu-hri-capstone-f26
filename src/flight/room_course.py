"""Surveyed room bounds and planned routes shared by flight routines."""

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from pidrone_pkg.msg import AnchorLayout

from localization import monotonic
from localization.fusion import anchor_outline


def surveyed_outline(frame):
    """Collect the surveyed layout even when one report contains only three anchors."""
    anchors = {}
    deadline = monotonic() + 3.0
    while len(anchors) < 4:
        remaining = deadline - monotonic()
        if remaining <= 0:
            break
        try:
            layout = rospy.wait_for_message('/pidrone/localization/anchors', AnchorLayout, timeout=remaining)
        except rospy.ROSException:
            break
        if (layout.header.frame_id == frame
                and 0 <= rospy.get_time() - layout.header.stamp.to_sec() <= .5
                and len(layout.anchor_ids) == len(layout.positions)):
            anchors.update((name, (p.x, p.y, p.z)) for name, p in zip(layout.anchor_ids, layout.positions))
    outline = anchor_outline(list(anchors), list(anchors.values()))
    if outline is None:
        raise RuntimeError('Routine requires a valid surveyed anchor layout in the room frame')
    return outline


def room_path(frame, points):
    path = Path()
    path.header.stamp = rospy.Time.now()
    path.header.frame_id = frame
    for x, y, z in points:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


class RoutinePath(object):
    """Keep the current planned path visible while its drone is armed or flying."""

    def __init__(self, drone):
        self.drone = drone
        self.path = None
        self.publisher = rospy.Publisher('/pidrone/routine/path', Path, queue_size=1, latch=True)
        self.timer = rospy.Timer(rospy.Duration(1.0), self.publish)

    def set(self, frame, points):
        self.path = room_path(frame, points)
        self.publish(None)

    def publish(self, _event):
        if self.path is not None and self.drone.mode in ('ARMED', 'FLYING'):
            try:
                self.publisher.publish(self.path)
            except rospy.ROSException as error:
                rospy.logwarn_throttle(5, 'Could not publish routine path: %s', error)

    def shutdown(self):
        self.timer.shutdown()
