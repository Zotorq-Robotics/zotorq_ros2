# zotorq_ros2

M7W 轮足机器狗的 ROS 2 对外 SDK：消息与服务定义、API 编号与错误码，以及接入文档。

## 支持环境

Ubuntu 22.04、ROS 2 Humble，RMW 使用 `rmw_fastrtps_cpp`。

## 内容

| 目录 | 内容 |
|---|---|
| `zotorq_msgs` | 状态消息、请求与应答头、电池数据来源枚举 |
| `zotorq_api` | 服务类型 `zotorq_api/srv/Call`，运动服务的 `api_id`、错误码与步态枚举 |
| `docs` | 接入文档 |

## 文档

| 文档 | 内容 |
|---|---|
| [状态读取指南](docs/ROS2状态读取指南.md) | 订阅机器人状态、接口包编译、Python 示例 |
| [高层运动指南](docs/ROS2高层运动指南.md) | 经 `/api/sport` 控制运动、遥控接管与急停、雷达与相机接收 |

运行任何运动程序之前，须阅读《高层运动指南》第 5 章（控制权与停止）。

## 编译

构建依赖枚举生成器 [zotorq_enum_generate](https://github.com/Zotorq-Robotics/zotorq_enum_generate)。

```bash
sudo apt install ros-humble-ros-base ros-humble-rmw-fastrtps-cpp \
  build-essential cmake python3-colcon-common-extensions python3-rosdep
mkdir -p ~/m7w_ws/src && cd ~/m7w_ws/src
git clone https://github.com/Zotorq-Robotics/zotorq_ros2.git
git clone https://github.com/Zotorq-Robotics/zotorq_enum_generate.git
cd ~/m7w_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # 首次使用 rosdep 须先 sudo rosdep init && rosdep update
colcon build --packages-up-to zotorq_api
source install/setup.bash
```

## 许可

专有软件，保留所有权利，见 [LICENSE](LICENSE)。
