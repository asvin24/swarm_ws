# A drone's current exploration goal, on /swarm/<drone_id>/claim (~2 Hz and on change).
# Peers use it to avoid choosing the same frontier and to predict where this drone is heading.
std_msgs/Header header
string drone_id
uint32 seq
bool has_goal           # false = nothing reachable to explore right now
float32 goal_x          # world frame
float32 goal_y
float32 cost            # the sender's own path cost to the goal
float32 committed_for   # s since the sender chose this goal (earlier commitment owns a frontier)
uint32 frontier_size    # cells in the frontier cluster
float32[] path_xy       # next ~3 m of the planned path, flattened x0,y0,x1,y1,...