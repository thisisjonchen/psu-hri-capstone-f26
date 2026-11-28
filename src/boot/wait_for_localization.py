#!/usr/bin/env python
"""Wait for localization readiness and a fresh ToF sample after a restart."""
from __future__ import print_function

import sys
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import Range
from std_msgs.msg import Bool

from localization import monotonic
from localization.position import valid_range


def main():
    rospy.init_node('restart_readiness', anonymous=True)
    range_timeout = float(rospy.get_param('/fusion/sensor_timeout', 0.5))
    ready = [False]
    reasons = {}
    range_stamp = [None]

    def local_ready(message):
        ready[0] = message.data

    def range_received(message):
        range_stamp[0] = (message.header.stamp.to_sec()
                          if valid_range(message.range, message.min_range, message.max_range) else None)

    def fresh_range():
        stamp = range_stamp[0]
        return stamp is not None and stamp > 0 and 0 <= rospy.get_time() - stamp <= range_timeout

    def diagnostic(message):
        for status in message.status:
            if status.name in ('fusion_localization', 'ekf_localization', 'uwb'):
                reasons[status.name] = (status.message if status.level else '', monotonic())

    def waiting_reason(range_ready):
        if not range_ready:
            return 'Waiting for fresh ToF range'
        reason = reasons.get('fusion_localization', ('', 0))[0]
        if reason == 'EKF odometry missing or stale' or not reason:
            reason = reasons.get('ekf_localization', ('', 0))[0] or reason
        if reason == 'Initializing: waiting for enough valid UWB fixes':
            detail, received = reasons.get('uwb', ('', 0))
            if detail and monotonic() - received <= 1.0:
                return 'Waiting for valid UWB fixes: ' + detail
            return 'Waiting for valid UWB fixes'
        return reason or 'Waiting for localization diagnostics'

    rospy.Subscriber('/pidrone/localization/fusion_status', DiagnosticArray, diagnostic)
    rospy.Subscriber('/pidrone/ekf/status', DiagnosticArray, diagnostic)
    rospy.Subscriber('/pidrone/localization/status', DiagnosticArray, diagnostic)
    rospy.Subscriber('/pidrone/localization/local_ready', Bool, local_ready)
    rospy.Subscriber('/pidrone/range', Range, range_received)
    started = monotonic()
    next_report = 1.0
    last_reason = None
    while not rospy.is_shutdown():
        range_ready = fresh_range()
        if ready[0] and range_ready:
            print('EKF initialized. Local flight estimate ready.')
            return 0
        elapsed = monotonic() - started
        if elapsed >= 75 or (elapsed >= 15 and not range_ready):
            break
        if elapsed >= next_report:
            reason = waiting_reason(range_ready)
            if reason != last_reason:
                print('Restarting: ' + reason)
                last_reason = reason
            next_report = elapsed + 1.0
        time.sleep(0.1)

    if fresh_range():
        print('Localization is not ready: ' + waiting_reason(True))
    else:
        print('ToF has no fresh valid range; check the TOF terminal. Restart did not complete.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
