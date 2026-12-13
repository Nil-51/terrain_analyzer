std_msgs/Header header

# 是否识别到隧道结构
bool tunnel_detected

# 隧道是否位于机器人前方
bool tunnel_in_front
bool can_turn

# 是否已经穿过隧道，可以恢复折头
bool tunnel_exited
# 隧道入口位置
float64 entry_x
float64 entry_y

# 机器人到隧道入口的距离
float64 entry_distance

# 隧道顶部尺寸
float64 tunnel_length
float64 tunnel_width