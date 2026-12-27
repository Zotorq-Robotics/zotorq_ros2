# M7W ROS 2 SDK 状态读取指南

> 只读接口文档 v1.8 · 2026-12-24 · Ubuntu 22.04、ROS 2 Humble。接入需要配套接口包；经客户网络接入另需已开通的外部网络配置。

本版提供 5 个订阅话题，不提供服务调用、运动控制、参数写入或设备维护。以下名称用于客户网络，接入时使用随设备交付的连接配置。

**上装板接本体控制主板的客户网口**时适用同样的名称与过滤规则。该网口另提供高层运动服务、雷达点云、彩色相机、关节状态、机器人模型与坐标变换，接入配置见《[高层运动指南](ROS2高层运动指南.md)》1.1 节，雷达与相机的接收见《高层运动指南》第 8 章。

## 1. 选择数据来源

显示机器人当前的运动模式时，订阅 `/lf/sportmodestate`。使用关节、姿态或里程计数据时，按下表选取话题。

| 话题 | 消息类型 | 参考频率 | 订阅设置 |
|---|---|---|---|
| `/lf/sportmodestate` | `zotorq_msgs/msg/SportModeState` | 50 Hz | best_effort，深度 1 |
| `/lf/lowstate` | `zotorq_msgs/msg/LowState` | 至多 50 Hz | best_effort，深度 1 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 随传感器更新 | best_effort，深度 1 |
| `/odom` | `nav_msgs/msg/Odometry` | 50 Hz | reliable，深度 10 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 50 Hz | 使用 tf2 监听 `odom → base_link` |

订阅方向为机器人到应用。`/tf` 仅包含 `odom → base_link`。本版暂不提供里程计：`/odom` 与 `/tf` 没有数据，见 2.3 节。频率为参考值。应用应记录最后一次收到数据的时间，断流时显示“数据已过期”。订阅前三个话题时需显式选择 best_effort。要求 reliable 的订阅端无法匹配仅提供 best_effort 的发布端。

## 2. 读取和解释状态

### 2.1 运动模式

`SportModeState.mode` 表示运动模式。持续显示时同时读取 `progress`、`gait_type` 与 `error_code`。

| mode | 名称 | 含义 |
|---|---|---|
| 16 | STANDBY | 待机 |
| 2 | STAND_UP | 起立中或已站稳。结合 `progress` 判断，达到 1 表示站立锁定 |
| 3 | DEFAULT_MODE | 运动模式 |
| 1 | STAND_DOWN | 正在趴下，完成后进入待机 |
| 0 | PASSIVE | 阻尼 |
| 18 | CARRY | 搬运 |

这些取值在 `SportModeState` 中以 `MODE_*` 常量给出（如 `SportModeState.MODE_STANDBY`），程序中引用常量，不手写数值。遇到未识别的模式值时显示“未知”，保留原值用于排查。运动状态中的 `error_code` 表示运控故障，非零时按故障处理。

### 2.2 关节与电池

`LowState.motor_state` 数组长度为 35。M7W 使用前 16 项，腿部每组三项依次为髋、大腿、小腿。关节位置 `q` 的单位为 rad，速度 `dq` 为 rad/s，估计力矩 `tau_est` 为 N·m。

| 部位 | 右前 | 左前 | 右后 | 左后 |
|---|---|---|---|---|
| 腿部下标 | 0–2 | 3–5 | 6–8 | 9–11 |
| 轮下标 | 12 | 13 | 14 | 15 |

`LowState` 中关节角的方向与零位采用 M7W 整机模型的定义。转轴为机身坐标系 `base_link` 的坐标轴（x 朝前、y 朝左、z 朝上），正方向按右手定则。

| 关节 | 下标（右前、左前、右后、左后） | 转轴 | 正方向 | 零位 |
|---|---|---|---|---|
| 髋 | 0、3、6、9 | x | 腿向左摆：左腿外展，右腿内收 | 腿在竖直平面内 |
| 大腿 | 1、4、7、10 | y | 腿向后摆 | 大腿竖直向下 |
| 小腿 | 2、5、8、11 | y | 小腿相对大腿向后摆 | 小腿与大腿成一直线 |
| 轮 | 12、13、14、15 | y | 着地时使机身前进 | 不定义，只使用速度 `dq` |

- 四条腿的转轴与正方向相同。全部关节为 0 时，四条腿竖直向下伸直，轮心在髋关节下方约 0.50 m。
- M7W 后腿的膝关节朝前弯，站立时后腿大腿、小腿的角度与前腿异号。按前后腿膝关节同向弯曲的四足机器人编写的关节角不能直接用于 M7W。
- 起立完成时的参考关节角（rad，依次为髋、大腿、小腿）：右前、左前为 (0, 0.7, −1.4)，右后、左后为 (0, −0.7, 1.4)。实际站姿由运控决定，可能随版本调整。

- 通过 `header.version` 与 `LowState.PROTOCOL_VERSION` 检查消息版本。数组下标 16–34、`version[2]`、`crc` 不用于本版应用。`wireless_remote` 已预留，外部接口约定全部置零。
- `LowState` 随电机反馈更新。内嵌的 IMU 和电池可能仍是上一次的有效样本，分别检查子消息时间戳。未取得有效电池数据时，不能把默认零值显示为电量耗尽。
- 电池电量 `bms_state.soc` 以百分比表示。`soh` 在这里表示电量可信度，值为 0 时将电量标为不可用。总电压单位为 mV，电流单位为 mA。

### 2.3 姿态与里程计

标准 IMU 消息使用 `orientation.x/y/z/w` 命名字段，`LowState.imu_state.quaternion` 按 `w, x, y, z` 排列。本版暂不提供里程计：机器人不发布 `/odom` 和 `odom → base_link` 的动态变换，运控状态中的位置、速度与机身高度恒为零，不能据此判断机器人的位置或是否静止；偏航角速度照常提供。里程计恢复后，初始化之后才有 `/odom` 和对应的动态变换，位姿在 `odom` 坐标系表达，速度在 `base_link` 坐标系表达。

## 3. 获取与编译接口包

接口包 `zotorq_msgs`、`zotorq_api` 与构建所需的 `zotorq_enum_generate` 均由仓库 `zotorq_ros2` 提供。

```bash
sudo apt install ros-humble-ros-base ros-humble-rmw-fastrtps-cpp \
  build-essential cmake python3-colcon-common-extensions python3-rosdep
mkdir -p ~/m7w_ws/src && cd ~/m7w_ws/src
git clone --recurse-submodules https://github.com/Zotorq-Robotics/zotorq_ros2.git
cd ~/m7w_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # 首次使用 rosdep 须先 sudo rosdep init && rosdep update
colcon build --packages-up-to zotorq_api
```

生成器 `zotorq_enum_generate` 以 git 子模块引入，克隆时须带 `--recurse-submodules`；GitHub 的 “Download ZIP” 不含子模块内容。
已经克隆的仓库在每次 `git pull` 之后执行 `git submodule update --init`。

每个新终端执行下列命令，域号按随设备交付的连接配置填写：

```bash
source ~/m7w_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=<域号>
unset ROS_LOCALHOST_ONLY
```

上装板经有线客户网口接入时，另须按《[高层运动指南](ROS2高层运动指南.md)》1.1 节限定只用有线网口（设置 `FASTRTPS_DEFAULT_PROFILES_FILE`），与机器人的通信不使用无线。

在 Docker 中运行须加 `--network=host --ipc=host`，否则能列出话题而收不到数据。

## 4. Python 示例

示例使用 ROS 2 Humble、Python 3.10、`rclpy` 和 `zotorq_msgs`。在已加载 ROS 2 和接口包环境、已配置外部连接的终端中运行。程序读取一帧运控状态并打印。

```python
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from zotorq_msgs.msg import SportModeState


def read_state(node, timeout_s):
    frames = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    sub = node.create_subscription(
        SportModeState, '/lf/sportmodestate', frames.append, qos)
    deadline = time.monotonic() + timeout_s
    while not frames:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('等待运控状态超时')
        rclpy.spin_once(node, timeout_sec=remaining)
    node.destroy_subscription(sub)
    state = frames[0]
    print('运动模式', state.mode, '动作进度', state.progress,
          '运控错误', state.error_code)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('m7w_state_reader')
    try:
        read_state(node, timeout_s=5.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()
```
