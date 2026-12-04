# The move the board reports running now, on /mongla/move_report (#615).
#
# From SROT's MV_STATE / MV_TYPE / MV_PROG, which the board streams every 300 ms
# while a move runs and stops between moves. Each field is fresh within
# srot_protocol.MOVE_REPORT_MAX_AGE_S or unknown: '' and NaN, never the phase
# last heard. A hint for the operator and the recorder; the terminal ACK on
# /mongla/move alone decides completion. Its own message, not fields on
# MonglaState, so every bag recorded before it still decodes.
std_msgs/Header header
string  phase      # idle/cruise/brake/turn/dive/style/hold/done, 'unknown N', or ''
string  type       # forward/back/strafe_left/strafe_right/turn/dive/stop/hold/style/arc, 'unknown N', or ''
float32 progress   # 0..1, NaN when not reported
