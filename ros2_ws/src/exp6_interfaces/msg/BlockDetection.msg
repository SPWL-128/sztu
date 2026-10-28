# 一个方块检测结果（M3 视觉接口）
string block_id          # 例：cube_red_f1_a1；无对应实体时为空
string color             # red / green / blue
float32 confidence       # 0..1
geometry_msgs/Pose pose  # 方块中心位姿，header.frame_id 在父消息里
geometry_msgs/Vector3 size  # 方块边长 [m]
