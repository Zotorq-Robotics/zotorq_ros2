# zotorq_ros2

M7W 轮足机器狗的 ROS 2 对外 SDK：消息与服务定义、API 编号与错误码、C++ 与 Python 客户端库、示例程序，以及接入文档。

## 支持环境

Ubuntu 22.04、ROS 2 Humble，RMW 使用 `rmw_fastrtps_cpp`。

## 内容

| 目录 | 内容 |
|---|---|
| `zotorq_msgs` | 状态消息、请求与应答头、电池数据来源枚举 |
| `zotorq_api` | 服务类型 `zotorq_api/srv/Call`，运动服务的 `api_id`、错误码与步态枚举 |
| `zotorq_enum_generate` | 由 YAML 生成 C++ 与 Python 枚举，编译上述两个包时使用 |
| `zotorq_sdk` | `/api/sport` 的 C++ 与 Python 客户端库，示例程序位于 `zotorq_sdk/examples/` |
| `docs` | 接入文档 |

## 文档

| 文档 | 内容 |
|---|---|
| [状态读取指南](docs/ROS2状态读取指南.md) | 订阅机器人状态、接口包编译、Python 示例 |
| [高层运动指南](docs/ROS2高层运动指南.md) | 经 `/api/sport` 控制运动、遥控接管与急停、雷达与相机接收 |

运行任何运动程序之前，须阅读《高层运动指南》第 5 章（控制权与停止）。

## 编译

```bash
sudo apt install ros-humble-ros-base ros-humble-rmw-fastrtps-cpp \
  build-essential cmake python3-colcon-common-extensions python3-rosdep
mkdir -p ~/m7w_ws/src && cd ~/m7w_ws/src
git clone --recurse-submodules https://github.com/Zotorq-Robotics/zotorq_ros2.git
cd ~/m7w_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # 首次使用 rosdep 须先 sudo rosdep init && rosdep update
colcon build --packages-up-to zotorq_sdk
source install/setup.bash
```

生成器 `zotorq_enum_generate` 以 git 子模块引入，克隆时须带 `--recurse-submodules`；GitHub 的 “Download ZIP” 不含子模块内容。
已经克隆的仓库在每次 `git pull` 之后执行 `git submodule update --init`。

## 示例程序

运行前按《高层运动指南》1.1 节完成网络配置，并在终端中加载工作空间。以 `ros2 run zotorq_sdk <名称>` 运行；
C++ 版本的名称带 `_cpp` 后缀，`cmd_vel_bridge` 只有 Python 版本。

| 名称 | 作用 | 机器人是否运动 |
|---|---|---|
| `read_state` | 读取一帧运控状态 | 否 |
| `state_monitor` | 监视状态话题的接收频率与数据新旧 | 否 |
| `perception_monitor` | 监视雷达与相机话题。深度数据缺省不发布，对应话题显示“未收到” | 否 |
| `switch_policy` | 在待机状态下切换运控策略槽位 | 否 |
| `sport_walk` | 起立、按给定速度行走、趴下 | **是** |
| `walk_switch_policy` | 行走中停车、切换策略、继续行走 | **是** |
| `cmd_vel_bridge` | 将导航输出的 `nav/cmd_vel` 转为运动指令 | **是** |

```bash
ros2 run zotorq_sdk read_state
ros2 run zotorq_sdk sport_walk --vx 0.2 --duration 3
```

运行会使机器人运动的示例时，须有人手持开机的遥控器并能看到机器人。遥控器关机或失联时，程序的指令照常执行，
急停键也不起作用，见《高层运动指南》第 5 章。

## 许可

专有软件，保留所有权利，见 [LICENSE](LICENSE)。
