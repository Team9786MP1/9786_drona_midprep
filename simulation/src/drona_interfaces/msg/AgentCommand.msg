# Simulation only (hybrid architecture): one drone agent's world-frame velocity
# for gazebo_command, which plays the part of that drone's firmware.
std_msgs/Header header
string drone_id
geometry_msgs/Vector3 velocity
string mode                    # IDLE (motors off), FLIGHT, HOLD or LAND (on-board landing)
