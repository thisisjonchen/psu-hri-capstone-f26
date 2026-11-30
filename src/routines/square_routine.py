#!/usr/bin/env python
"""Fly a solo 1 m square at 0.75 m with continuous UWB, then return to Home.

Place the drone on the marked center. The square is aligned with map X/Y.
"""

import argparse
import os
import sys

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from pidrone_pkg.msg import AnchorLayout

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight.drone_controller import Drone
from localization import monotonic
from localization.fusion import anchor_outline, inside_outline


SIDE_M = 1.0
HEIGHT_M = 0.75
TRANSIT_SPEED_M_S = 0.15
CORNER_HOLD_S = 1.0
HOME_HOLD_S = 5.0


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
        raise RuntimeError('Square requires a valid surveyed anchor layout in the room frame')
    return outline


def prepare_course(drone):
    _, _, frame = drone.room_position()
    outline = surveyed_outline(frame)
    diagnostics = rospy.wait_for_message('/pidrone/localization/fusion_status', DiagnosticArray, timeout=2.0)
    status = next((entry for entry in diagnostics.status if entry.name == 'fusion_localization'), None)
    if status is None or not any(field.key == 'uwb_airborne_aiding' and field.value == 'True'
                                 for field in status.values):
        raise RuntimeError('Square requires continuous UWB')
    if status.level != DiagnosticStatus.OK:
        raise RuntimeError('Room localization is unavailable: ' + status.message)

    x, y, home_frame = drone.room_position()
    if home_frame != frame:
        raise RuntimeError('Room frame changed during square preflight')
    half = SIDE_M / 2.0
    offsets = (('NW', -half, half), ('NE', half, half),
               ('SE', half, -half), ('SW', -half, -half))
    corners = [(label, (x + dx, y + dy, frame), CORNER_HOLD_S) for label, dx, dy in offsets]
    course = corners + [corners[0], ('Home', (x, y, frame), HOME_HOLD_S)]
    if any(not inside_outline(target[:2], outline) for _, target, _ in course):
        raise RuntimeError('Move the launch point so the entire square is inside the surveyed anchors')
    rospy.loginfo('Square Home in %s at %.3f, %.3f', frame, x, y)
    return course


def course_path(course):
    path = Path()
    path.header.stamp = rospy.Time.now()
    path.header.frame_id = course[-1][1][2]
    for _, (x, y, frame), _ in [course[-1]] + course:
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = path.header.stamp
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.position.z = HEIGHT_M
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight on one drone')
    if not parser.parse_args().fly:
        parser.print_help()
        return

    rospy.init_node('square_routine', disable_signals=True)
    drone = Drone()
    drone.ready()
    course = []
    paths = []
    path_pub = rospy.Publisher('/pidrone/routine/path', Path, queue_size=1, latch=True)

    def before_arm():
        course.extend(prepare_course(drone))
        paths.append(course_path(course))

    def publish_path(_event):
        if paths and drone.mode in ('ARMED', 'FLYING'):
            try:
                path_pub.publish(paths[0])
            except rospy.ROSException as error:
                rospy.logwarn_throttle(5, 'Could not publish square path: %s', error)

    path_timer = rospy.Timer(rospy.Duration(1.0), publish_path)
    try:
        drone.takeoff(hold_xy=True, height=HEIGHT_M, before_arm=before_arm)
        for label, target, seconds in course:
            x, y, frame = target
            rospy.loginfo('Square waypoint %s at %.3f, %.3f in %s', label, x, y, frame)
            drone.unlock_xy()
            drone.move_to(x, y, frame, speed_limit=TRANSIT_SPEED_M_S)
            drone.lock_xy(room_target=target)
            rospy.loginfo('Holding square waypoint %s for %.0f seconds', label, seconds)
            drone.hover(seconds)
    finally:
        try:
            if drone.mode != 'DISARMED':
                drone.finish(hold_xy=True)
        finally:
            path_timer.shutdown()


if __name__ == '__main__':
    main()
