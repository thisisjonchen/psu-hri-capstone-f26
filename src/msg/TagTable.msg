# A drone's AprilTag table for the current routine run. Entry i of each array is one
# tag on the floor (map frame); the newest reading of each tag wins between drones.
std_msgs/Header header
int32[] tag_ids
float64[] tag_x
float64[] tag_y
# When each reading was taken, or when the routine set it.
time[] tag_observed
# Set by the leader after pickup; the payload then follows the drones' midpoint.
bool payload_attached
