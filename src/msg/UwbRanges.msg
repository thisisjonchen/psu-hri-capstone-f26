# One PANS report, stamped at serial receipt. Distances are slant ranges in meters.
# Each distance corresponds to the anchor at the same index. Zero means unavailable.
std_msgs/Header header
string[] anchor_ids
geometry_msgs/Point[] positions
float64[] distances
