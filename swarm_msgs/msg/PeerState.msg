# Broadcast by every drone at ~10 Hz on /swarm/<drone_id>/state.
# Positions are in the shared WORLD frame (ENU, metres): the drone's local
# position plus its origin offset. Receivers never need to know the sender's offset.
std_msgs/Header header
string drone_id
uint32 seq              # increments by 1 per message; gaps = lost packets
bool pose_valid         # false until the sender has a local position
float32 x               # world x (East)
float32 y               # world y (North)
float32 z               # LOCAL z of the sender (its own frame)
float32 height          # metres above the sender's takeoff point (NaN if unknown)
float32 vx
float32 vy
float32 yaw             # rad, ENU
bool armed
string mode             # ArduPilot flight mode, e.g. GUIDED
uint8 status            # one of STATUS_* below (mirrors drone_api_new.Status)

uint8 STATUS_INIT=0
uint8 STATUS_READY=1
uint8 STATUS_TAKEOFF=2
uint8 STATUS_FLYING=3
uint8 STATUS_DONE=4
uint8 STATUS_LANDING=5
uint8 STATUS_OVERRIDDEN=6
uint8 STATUS_FAULT=7