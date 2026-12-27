Header header

# 协议版本：发布方将 header.version 填为此值，订阅方据此识别字段定义是否一致。
# 字段布局变化时加 1；0 保留为未填写。类型与 Header.version 相同
uint32 PROTOCOL_VERSION=1

uint32[2] version          # 保留，目前不用
uint8 mode_pr              # 状态模式位，默认是0。表示当前 特殊关节 数据是内部算法处理，还是原始数据。（0：内部算法处理。1：原始数据，用户需自行处理。无特殊关节数据时，此位数据无效。）
uint8 mode_machine         # 表示当前是那种机
uint32 tick                # 1ms计时，按1ms递增
ImuState imu_state         # IMU数据
MotorState[35] motor_state # 电机数据
BmsState bms_state         # 电池状态数据
uint8[40] wireless_remote  # 遥控器SBUS原始通道数据。
uint32[4] reserve          # 保留，目前不用。
uint32 crc                 # CRC32校验。