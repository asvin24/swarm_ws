# Rare, important notifications on /swarm/<drone_id>/event (reliable, transient-local).
# NEVER the basis of a safety decision: every drone's own safety logic is local.
# Events only inform peers.
std_msgs/Header header
string drone_id
uint32 seq
uint8 type              # one of TYPE_* below (mirrors drone_api_new.EventType)
string detail

uint8 TYPE_READY=0
uint8 TYPE_OVERRIDE=1
uint8 TYPE_ABORT=2
uint8 TYPE_DONE=3