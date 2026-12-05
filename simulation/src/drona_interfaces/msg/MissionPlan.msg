# Flight plan from the coordinator (mission node) to every drone agent
# (hybrid architecture). Republished at 5 Hz: the header stamp is also the
# coordinator heartbeat. Every agent computes its own reference from it, so the
# drones keep flying the plan if the coordinator stops.
std_msgs/Header header
uint32 plan_id                 # changes on every new command; 0 = no plan yet
string command                 # IDLE, FLY, HOLD or LAND
string kind                    # mission kind for FLY (line, circle, line_circle_wave, ...)
float64 start_time             # node-clock seconds at which this command's reference time is zero
float64 altitude
float64 spacing_scale
float64 radius
float64 wave_amplitude
float64 wave_period
float64 line_wave_sec
string[] drone_ids             # d1 ... dN, the order of the arrays below
geometry_msgs/Point[] start_positions
geometry_msgs/Vector3[] start_velocities
