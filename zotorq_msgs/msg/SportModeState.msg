# 运控状态，话题 /sportmodestate 与 /lf/sportmodestate。
# position、velocity、yaw_speed、body_height 取自里程计，初始化前为零，不能仅凭零值判断里程计是否已初始化。
# 里程计暂不对外提供时，position、velocity、body_height 恒为 0，yaw_speed 照常填写。

# mode 的取值。GetState 返回的 fsm_id 使用同一套编号
int32 MODE_UNDEFINED = -1        # 无对应取值
int32 MODE_PASSIVE = 0           # 被动（关节阻尼）
int32 MODE_STAND_DOWN = 1        # 趴下
int32 MODE_STAND_UP = 2          # 站起
int32 MODE_DEFAULT = 3           # 默认运动模式，此状态下接受 Move、StopMove
int32 MODE_RECOVERY = 12         # 翻身恢复（规划中）
int32 MODE_BASE_HEIGHT_CTRL = 13 # 机身高度控制（规划中）
int32 MODE_EULER = 15            # 机身欧拉角控制（规划中）
int32 MODE_STANDBY = 16          # 待机（零力矩）
int32 MODE_CARRY = 18            # 搬运（腿关节保持进入时的位置，轮关节施加阻尼）

Header header
int32       mode                 # 运控内部状态，取值见上方 MODE_*
uint8       gait_type            # 取值由 zotorq_api 的 sport.gait_type 定义
float32     progress             # 当前动作进度，0–1
int32       error_code           # 运控错误
float32[12] foot_position_body   # 4 个轮心在机身坐标系下的位置 (x, y, z)，m
float32[12] foot_speed_body      # 4 个轮心在机身坐标系下的速度 (x, y, z)，m/s
float32[3]  position             # 机身位置，odom 系，m
float32[3]  velocity             # 机身速度，odom 系，m/s
float32     yaw_speed            # 角速度在 odom 系 z 轴上的分量，rad/s
float32     body_height          # base_link 原点到轮接地平面的高度（平地假设），m
uint8       policy_slot          # 当前运控策略槽位号，0 起，可用槽位随机型与配置而定
