# Routine heartbeat, not a new camera observation. run_started identifies the
# synchronized routine attempt; observation_stamp retains actual image time.
std_msgs/Header header
time run_started
uint32 generation
string phase
bool confirmed
time observation_stamp
