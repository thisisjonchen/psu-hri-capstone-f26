# Readiness for arming or takeoff.
# A ready report uses the oldest input timestamp.
std_msgs/Header header
string mode
bool paired  # Reserved for compatibility; local readiness leaves this false.
bool ready
string reason
