# One absolute heading observation paired with the board yaw at that capture time.
# header.stamp is the visual observation's ROS capture time; frame_id is "pool".
# Publish reliable/volatile: a retained correction must not cross a board reboot.
std_msgs/Header header
float64 board_yaw_deg
float64 absolute_yaw_deg
