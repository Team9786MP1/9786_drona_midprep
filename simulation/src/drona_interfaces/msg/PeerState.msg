# State one drone agent shares with every other agent, peer to peer
# (hybrid architecture), about 25 Hz. Also read by the coordinator,
# the dashboard and the flight logger.
std_msgs/Header header
string drone_id
uint32 seq
uint32 plan_id                 # plan this agent is following (0 = none)
string mode                    # NOT_READY, READY, FLYING, HOLD, LANDING, LANDED, EMERGENCY
string intent                  # NONE, HOLD or LAND: what this agent asks the whole swarm to do
string reason
string phase                   # phase of the plan reference this agent is flying
bool armed                     # motors running (hardware) / flight enabled (simulation)
bool position_valid
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Point target
float32 link_age               # s since this drone's telemetry last changed; -1 if not applicable
float32 lag                    # m, horizontal distance behind its own reference (0 outside the formation phases)
float64 plan_clock             # s, this agent's plan time (agents agree on it; it runs slower while a drone lags)
