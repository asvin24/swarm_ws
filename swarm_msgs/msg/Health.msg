# Broadcast by every drone at ~1 Hz on /swarm/<drone_id>/health.
# For DISPLAY only (the laptop dashboard): on real hardware MAVROS topics stay on each Pi,
# so this is the only way to see a drone's RC and watchdog from another machine.
# Never the basis of a safety decision.
std_msgs/Header header
string drone_id
uint32 seq
bool fcu_connected      # MAVROS has an FCU heartbeat
float32 rc_hz           # rc/in messages per second over the last ~1.5 s
float32 rc_age          # s since the last rc/in message (-1 = never received)
uint16 ch1              # latest roll stick value (0 = none)
uint16 ch2              # latest pitch stick value (0 = none)
bool rc_watched         # false = RC monitoring disabled (--no-rc)
bool prearm_ok          # the RC pre-arm check would allow arming right now
string prearm_problem   # first problem found by the pre-arm check ("" if none)
bool watchdog_active    # the override watchdog is armed (between arming and landing)
bool overridden         # a manual override has happened (latched until restart)
string override_reason  # "<kind>: <text>" or ""
float32 cpu_load        # 1-minute load average of the drone's computer
float32 scan_lag        # s, recent delay between taking a LiDAR scan and receiving it
uint32 scans_dropped    # scans not shared because no pose matched their time