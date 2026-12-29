# M7W ROS 2 SDK 高层运动指南

> 运动接口文档 草案 v0.17 · 2026-12-28 · Ubuntu 22.04、ROS 2 Humble。适用于**上装板经客户网口接入本体控制主板**（1.1 节）。`/api/sport` 在主板安装该网口的隔离配置后提供；雷达与相机的接收见第 8 章。

本文说明如何经 `/api/sport` 让 M7W 起立、进入运动、行走、停车与趴下，如何判断机器人能否运动、请求为何被拒、动作是否完成，以及遥控接管与程序退出时机器人的行为。接口包的取得与编译、状态话题的订阅方法见《状态读取指南》，只用接口包编写的完整示例见第 7 章。

## 1. 调用方式

`/api/sport` 是一个 ROS 2 服务，类型为 `zotorq_api/srv/Call`。全部方法共用这一个服务，以请求头的 `api_id` 区分。

| 字段 | 填法 |
|---|---|
| `header.api_id` | 方法编号，见第 2 章，取 `zotorq_api.sport.api_id` 中的常量 |
| `header.id` | 请求编号，由调用方生成，应答原样带回，用于把应答对应到请求 |
| `parameter` | JSON 对象的字符串，无参数的方法填空字符串 |
| 其余请求头字段 | 不需要填写。`lease_id`、`priority` 目前不起作用，不能据此取得独占控制权 |
| 应答 `header.code` | 结果，0 为成功，其余见 2.2 节 |
| 应答 `data` | JSON 字符串，只有 GetState 有内容，其余为空字符串 |

- 首次调用前以限时等待服务出现（`wait_for_service`）。机器人的运控服务未就绪时，客户网络上没有 `/api/sport`，等待会超时。
- 每次调用都设超时，超时后放弃该请求。应答丢失时，先以 GetState 或 `/lf/sportmodestate` 查明状态，再决定是否重发，不要直接重复动作请求。
- 状态切换类方法（起立、进入运动、趴下、阻尼、搬运）返回 0 只表示**已受理**，动作的进度与结果看 `/lf/sportmodestate`（第 3 章）。
- Python 中以异步调用（`call_async`）加限时等待，不要在回调中同步等待应答。

### 1.1 接入方式

上装板以网线接本体控制主板的客户网口（直连，或经机器人内部交换机），使用独立的外部域。机器人内部的 ROS 域与话题在该网口上不可见，上装板发布的话题不会进入机器人内部。

| 内容 | 话题或服务 | 订阅要求 | 现状 |
|---|---|---|---|
| 状态 | 见《状态读取指南》 | 见该指南 | 随整机启动 |
| 雷达点云 | `/front_lidar/points`、`/rear_lidar/points` | best_effort。约 10 Hz，单帧约 1 MB，坐标系为 `front_lidar`、`rear_lidar` | 有订阅时传输。实机已核对（1.2 节） |
| 坐标变换 | `/tf_static` | reliable，transient_local | 随整机启动。实机已核对（1.2 节） |
| 模型与关节 | `/robot_description`、`/joint_states` | 前者 reliable、transient_local，后者 best_effort | 同上。模型引用的网格文件不随接口提供 |
| 彩色图像 | `/front_camera/color/image_raw/compressed`、`/rear_camera/color/image_raw/compressed`（JPEG，848×530，15 Hz） | best_effort。推荐使用 | 有订阅时传输。实机已核对（1.2 节） |
| 原始彩色图像 | `/<相机>/color/image_raw`（rgb8） | best_effort。单路约 20 MB/s，按需订阅 | 有订阅时传输。实机已核对（1.2 节） |
| 相机内参 | `/<相机>/color/camera_info` | best_effort | 有订阅时传输。实机已核对（1.2 节） |
| 高层运动 | `/api/sport` | 第 2 章 | 网口隔离安装后提供。实机核对范围见 1.2 节 |

深度图像与深度点云缺省不发布：`/<相机>/depth/` 下的话题存在但没有数据。接收方法、坐标系与示例见第 8 章。

上装板按下表配置。IP 地址、接线位置与域号由机器人负责人提供。

| 事项 | 要求 |
|---|---|
| 网口 | 机器人负责人指定的静态 IP，与客户网口同网段，不设网关；启用了防火墙时放行该网口。主板只接受该地址 |
| ROS 2 | 全部节点（含导航）使用外部域号与 `rmw_fastrtps_cpp`，不设 `ROS_LOCALHOST_ONLY`，并按下文限定只用有线网口 |
| 时钟 | 与主板一致。点云与 `/tf_static` 带主板时钟的时间戳 |
| 传感器订阅 | 点云、图像与内参订阅方的可靠性须为 best_effort，按 reliable 订阅时收不到数据。RViz 中相应显示项的 Reliability Policy 改为 Best Effort |
| 里程计 | 机器人当前不提供里程计（`/odom` 无数据，运控状态中的速度与位置恒为零），定位与导航须由上装以雷达等自行估计 |

**与机器人的通信只走有线，不使用无线。** ROS 2 缺省使用全部网口：上装另有 Wi-Fi 或 4G 时，上装的请求可能发到同一无线网络中的其他机器人，而机器人主板只经有线网口收发。把下面的内容保存为 `~/m7w_dds.xml`：

```xml
<?xml version="1.0" encoding="UTF-8"?>
<!-- 上装板的 Fast DDS 配置：与机器人的通信只走有线网口。192.168.5.4 换为指定的上装地址 -->
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>wired</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>192.168.5.4</address></interfaceWhiteList>
    </transport_descriptor>
    <transport_descriptor>
      <transport_id>local</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
    </transport_descriptor>
    <transport_descriptor>
      <transport_id>shm</transport_id>
      <type>SHM</type>
      <segment_size>33554432</segment_size>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="m7w_wired" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>wired</transport_id>
        <transport_id>local</transport_id>
        <transport_id>shm</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
```

在运行任何 ROS 2 节点或命令（含 `ros2 topic`、RViz）的终端中加载，并写入开机启动的服务：

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/m7w_dds.xml
ros2 daemon stop    # 使 ros2 命令按新配置重新启动后台进程
```

漏设本变量的节点仍使用全部网口，请求可能发到其他机器人。

经机器人内部交换机接入时（M7WB），该网段上还接有机器人的两台雷达（`192.168.5.200`、`192.168.5.201`），上装须遵守：

- 只使用指定的 IP，不得改用其他地址，尤其不得使用雷达地址；
- 不得访问或配置雷达，雷达数据从本章所列话题取得；
- 主板缺省只响应 ROS 2 通信，不响应 `ping` 与 SSH（安装时打开维护连接的机器人除外）。一律以能否收到话题判断 ROS 2 是否连通。

### 1.2 实机验收范围

下表为 2026-12-24 在 M7WB 实机上经本接口核对的范围。未列为已核对的内容不作承诺；M7WA 机型尚未在实机核对。

| 类别 | 已核对 | 尚未核对 |
|---|---|---|
| 运动 | GetState、StandUp、EnterLocomotion、Move、StopMove、StandDown；低速的前进、后退、左右横移与左右转向（0.2 m/s、0.15 m/s、0.3 rad/s 以内）；第 7 章示例 | 更高速度、停车距离、默认槽位以外的策略、经本接口调用 Damp 与 EnterCarry |
| 遥控与停止 | 接管与恢复；趴姿与站立中的急停与解除；静止站立时遥控器失联 | 行走中的急停与失联、故障进入阻尼、运动程序被强制结束 |
| 状态 | `/lf/sportmodestate`、`/lf/lowstate`、`/imu/data` 的接收 | — |
| 感知 | 静止状态下前后雷达点云、彩色压缩图像、原始彩色图像、内参、`/tf_static`、`/robot_description`、`/joint_states` 的接收，前后雷达与相机的对应；低速运动中（0.2 m/s、0.3 rad/s 以内）前后雷达点云、彩色压缩图像、`/joint_states` 与 `/imu/data` 的接收频率与静止时一致 | 点云的线号与逐点时间、数据延迟、点云运动畸变与图像拖影、较高速度下与长时间运行的接收、外参标定精度 |

## 2. 方法说明

### 2.1 方法总表

| 方法 | api_id | 参数 | 受理条件 | 受理后的结果 | 完成判据 |
|---|---|---|---|---|---|
| GetState | 2012 | 无 | 任何状态 | 返回当前状态（2.3 节） | 应答即结果 |
| StandUp | 2004 | 无 | 待机且满足起立条件（2.2 节），或已在起立、站立、运动中 | 从待机起立，运动中停稳后转站立，起立中重复调用不重启动作 | `mode` 为 2 且 `progress` 为 1 |
| EnterLocomotion | 2016 | 无 | 站立完成（`mode` 2，`progress` 1），当前策略已就绪；运动中重复调用返回 0 | 进入运动，可以行走 | `mode` 为 3 |
| Move | 2008 | `vx`、`vy`、`vyaw` | 运动中（`mode` 3），且未被遥控接管（5.1 节） | 更新速度目标，保持 0.5 s | 见第 6 章 |
| StopMove | 2003 | 无 | 任何状态 | 清除 Move 来源的速度目标，其他来源仍有效 | 应答确认清除，停稳判断见 5.2 节 |
| StandDown | 2005 | 无 | 已站立、运动中、搬运中、阻尼中；待机与趴下中重复调用返回 0、无动作 | 运动中先等停稳再趴下；阻尼中待关节停稳后回到待机 | `mode` 为 16 |
| Damp | 2001 | 无 | 任何状态；待机中返回 0、保持待机 | 进入阻尼后电机只提供阻尼，**站立或行走时机器人会倒下** | `mode` 为 0，待机时仍为 16 |
| SwitchPolicy | 2017 | `policy_slot` | 待机、已站立、运动中、阻尼、搬运；运动中切换到不同步态的槽位须先停稳 | 选择策略槽位；非运动状态下次进入运动时生效 | GetState 的 `policy_slot` 为所选槽位 |
| EnterCarry | 2018 | 无 | 待机，且电机就绪、无电机故障；搬运中重复调用返回 0 | 各腿关节保持进入时的位置，便于抬起搬运 | `mode` 为 18 |

- 除上表外，`/api/sport` 的其他方法（SwitchGait 2009 等）可被调用，但本版不提供说明、不作承诺，应用不应使用。未实现的方法返回 3203，未知的 `api_id` 返回 -1。
- 起立中重复 StandUp、趴下中重复 StandDown 都返回 0，动作继续。起立中请求 StandDown、趴下中请求 StandUp 返回 4206。Damp 可以中断这两个动作。
- 由运动转入站立或趴下，须先停止行走：速度为零且关节停稳持续一段时间后才转换，此前请求已受理、`mode` 仍为 3。
- 搬运只能从待机进入，离开搬运只能以 StandDown（回到待机）或 Damp。由搬运起立须先 StandDown 回到待机。

### 2.2 不受理时的返回

| `header.code` | 含义 | 典型情形 | 处置 |
|---|---|---|---|
| 4206 | 当前状态不允许该动作 | 未站立就请求进入运动；非运动状态下 Move；起立条件不满足（传感器数据中断、电机未就绪、机身倾斜过大、存在严重故障）；被遥控接管后 Move | 以 GetState 或 `/lf/sportmodestate` 查明状态，按第 3 章处理 |
| 4205 | 功能未初始化 | 运控刚启动、尚未就绪；所选策略槽位未配置或未加载 | 稍后重试；SwitchPolicy 改选已配置的槽位 |
| 4207 | 整机限制 | 电量过低等整机级限制生效期间请求起立、进入运动或搬运 | 解除限制（如充电）后重试 |
| 4208 | 遥控器已急停 | 遥控器急停之后，本程序调用 Damp、StopMove、GetState 以外的方法 | 停止当前任务，由操作者以遥控器解除（5.1 节）；本程序不能解除 |
| 3204 | 参数错误 | JSON 无法解析、缺少字段、字段重复、数值非有限、整数字段给了小数 | 修正参数 |
| 3203 | 方法未实现 | 2.1 节以外尚未实现的方法 | — |
| 4201 | 服务端繁忙 | 动作请求在极短时间内大量堆积 | 降低请求频率 |
| 3202 | 服务端内部错误 | 服务端处理异常 | 记录后联系技术支持 |

起立条件：机器人在待机，电机与姿态传感器数据正常，16 个电机均已使能且无错误，机身未翻倒，没有严重故障，当前策略已加载。起立从当前姿态开始，不要求先摆成趴姿。

### 2.3 GetState 的返回

`data` 为 JSON 对象：

| 字段 | 含义 |
|---|---|
| `fsm_id` | 运动模式，与 `SportModeState.mode` 相同（3.1 节） |
| `fsm_name` | 运动模式的名称，如 `STANDBY`、`DEFAULT_MODE` |
| `policy_slot` | 当前策略槽位，与 `SportModeState.policy_slot` 相同 |
| `speed_level`、`auto_recovery_switch`、`process_state` | 保留，不要依据其取值 |

## 3. 判断能否运动与动作是否完成

### 3.1 运动模式与进度

持续订阅 `/lf/sportmodestate`，读 `mode`、`progress` 与 `error_code`。晚启动的程序订阅后即可取得当前状态，也可随时调用 GetState。

| `mode` | 名称 | 含义 | 可以调用 |
|---|---|---|---|
| 16 | STANDBY | 待机，电机不出力，可人工摆放 | StandUp、EnterCarry |
| 2 | STAND_UP | `progress` 小于 1 为起立中，等于 1 为已站稳 | 站稳后 EnterLocomotion、StandDown |
| 3 | DEFAULT_MODE | 运动中 | Move、StopMove、StandDown |
| 1 | STAND_DOWN | 趴下中，完成后进入待机 | 等待 |
| 0 | PASSIVE | 阻尼，因 Damp 或故障进入 | StandDown（回到待机） |
| 18 | CARRY | 搬运 | StandDown、Damp |

判断「能否运动」：`mode` 为 3 且 `error_code` 为 0 时可以发送 Move。只有 `mode` 为 2、`progress` 为 1 且无错误时才请求 EnterLocomotion。其他模式下不要单凭进度判断起立结果。

### 3.2 运控错误 `error_code`

| 取值 | 含义 |
|---|---|
| 0 | 无错误 |
| 4206 等 | 已受理的请求在执行时条件不再满足而未执行，取值与 2.2 节相同；下一次请求被受理时清除 |
| 7 位数（21xxxxx） | 运控检出的故障，见下表。严重故障使站立或行走中的机器人进入阻尼（`mode` 0），故障码保持到阻尼解除 |

| 故障码 | 含义 |
|---|---|
| 2101001 | 电机数据中断 |
| 2101002 | 姿态传感器数据中断 |
| 2102001 | 电机数据异常 |
| 2102002 | 姿态传感器数据异常 |
| 2102003 | 控制输出异常 |
| 2103001 | 电机报错或未就绪 |
| 2106001 | 姿态异常（翻倒） |
| 2106002 | 关节越限 |
| 2107001 | 策略输出异常 |
| 2107002 | 策略推理超时 |
| 2109001 | 起立、趴下等过渡动作未在时限内完成 |

阻尼中调用 StandDown：阻尼持续一段时间、关节停稳后回到待机，故障码随之清除。故障仍然存在时，起立条件不满足，StandUp 返回 4206。

## 4. 典型时序

```text
StandUp ──► 等待 mode=2 且 progress=1 ──► EnterLocomotion ──► 等待 mode=3
   ──► 周期调用 Move ──► StopMove ──► StandDown ──► 等待 mode=16
```

1. 确认 `mode` 为 16、`error_code` 为 0，调用 StandUp。
2. 等待 `mode` 为 2 且 `progress` 为 1。等待须设超时；超时或 `mode` 变为 0 时，读 `error_code` 判断原因，不要重复起立。
3. 调用 EnterLocomotion，等待 `mode` 为 3。
4. 周期调用 Move（第 6 章）。
5. 任务结束时先 StopMove，再 StandDown，等待 `mode` 为 16。

## 5. 控制权与停止

### 5.1 遥控器优先

机器人以遥控器为最高优先级的速度来源，按键操作见 5.3 节。遥控器发出速度时即**接管**：本程序已下发的速度作废，此后 Move 返回 4206；遥控器停止发送后速度归零，不恢复本程序的速度。

接管结束后，程序调用 StopMove 确认，Move 才恢复受理；接管期间调用的 StopMove 不算数。程序可据「`mode` 为 3 而 Move 返回 4206」判断已被接管。

遥控器**急停**（使机器人进入阻尼）之后，本程序只能调用 Damp、StopMove 与 GetState，其余方法（含起立、趴下、进入运动、Move）返回 4208，机器人不会因本程序的请求重新站起。待机中遥控器急停同样如此。锁定一直保持到操作者在急停之后拨动过站立键（由亮到灭）或使机器人起立为止，遥控器不自行解除。操作者以遥控器使机器人趴下或起立后解除，本程序此后照常调用，须从待机重新开始第 4 章的时序。

上述锁定依赖本体软件 2026-12-23 起的版本。使用前向机器人负责人确认交付的机器人已部署；未经确认时，按过急停后须立即结束运动程序。

**遥控器失联不停止运动程序。** 遥控器关机、超出范围或电量耗尽时，本程序的请求照常受理，机器人继续执行速度指令，此时急停键也不起作用。本版接口不提供遥控链路状态，程序无法自行判断，因此：

- 运动程序运行期间须有人手持开机的遥控器，并能看到机器人；
- 发现遥控器失联时立即结束运动程序（第 7 章的示例按 Ctrl+C 后停车并趴下），不要等遥控器恢复；
- 接管之后失联的，仍按接管处理，Move 返回 4206。

重新连接后，遥控器以当时的开关位置为基准，不发出起立、趴下等动作指令；失联期间按过急停键的，重新连接时可能触发急停。

### 5.2 停止与退出

| 情形 | 机器人的行为 |
|---|---|
| 调用 StopMove | 清除 Move 目标。没有其他速度来源时减速至停稳，保持 `mode` 3 |
| 停止调用 Move 或程序退出 | 最后一次受理的 Move 到期后目标失效。无其他速度来源时减速，保持运动模式，不自动趴下 |
| 调用 StandDown | 停稳后趴下，回到待机 |
| 调用 Damp | 立即进入阻尼，站立或行走中的机器人会倒下，只在紧急情况或机器人已处于安全姿态时使用 |
| 遥控器关机或失联 | 不停止运动程序，Move 照常受理；急停键失效（5.1 节） |

- StopMove 清除共享的 Move 目标，不区分外部程序。只运行一个运动程序。遥控器等其他来源仍然有效。
- StopMove 成功、指令到期或 `mode` 为 3 都不能证明机身停稳。需要验证停车时，在有效、连续的 `/odom` 上检查机身前向、横向和偏航速度持续接近零。无有效里程计时不能根据全零字段判断；当前版本暂不提供里程计（`/odom` 无数据，运控状态中的速度恒为零）。仿真验收使用真值，停车请求或进程退出 3 s 后检查最近 1 s 的三轴平均速度绝对值分别小于 0.1 m/s、0.1 m/s、0.1 rad/s。这组判据仅用于仿真。
- 运动程序宜按以下约定处置（第 7 章的示例即如此）：起立前先发一次 StopMove；`Move` 返回 4206 或任一请求返回 4208（被接管或急停）、机器人离开运动状态时，不再发送请求；其他失败、应答或动作等待超时、Ctrl+C：本程序已使机器人起立的，先发 StopMove，站立或运动中再发 StandDown 交还，不重发原动作。进程被强制结束会中断刷新；异常退出后，已受理的动作可能继续执行，须由操作者复核当前状态。
- 急停由遥控器承担，应用程序不能代替。机器人目前没有不经软件的硬件急停；遥控器失联时急停无效（5.1 节）。

### 5.3 遥控器操作

机器人配用云卓 G30 遥控器。运行运动程序的现场须有一人专门持遥控器，看得到机器人，拇指放在急停键旁。

**开机时的开关位置。** 启动运动程序前按下表设置，两根摇杆松开至少 0.5 s。

| 开关 | 位置 | 作用 |
|---|---|---|
| H（HOME，右下角） | — | 急停，按一次即触发 |
| L1 | 灭 | 站立键：按亮请求起立，按灭请求趴下 |
| SW1 | 中档 | 模式开关：最下为运动档 |
| L2 | 灭 | 搬运键 |
| SW2、R1 | SW2 最上、R1 灭 | 选择策略槽位，上述位置为默认槽位 0 |

按键的灯和开关的位置表示操作请求，不表示机器人的状态，以机器人的实际动作为准。开机时 L1 亮着的，先按灭。

**急停。**

1. 按一次 H，松开两根摇杆，人员退开。
2. 机器人进入阻尼，站立中机身下沉着地。不要用手扶。
3. 不要再按 H 尝试恢复，也不要以关闭遥控器代替急停。

**解除急停。**

1. 排除危险，确认机器人已趴稳、两根摇杆松开、L2 灭。
2. L1 亮着的，按灭；原本灭着的，按亮再按灭。
3. 机器人回到待机（`mode` 16），运动程序从待机重新开始第 4 章的时序。

**接管。** 程序控制机器人行走时：

1. 将 SW1 拨到最下。
2. 按亮 L1（已亮的不必再按）。此时遥控器即接管，摇杆未动也是如此，程序的 Move 返回 4206。
3. 两根摇杆先松开一次，再轻推：左杆控制前进、后退与横移，右杆控制转向。

**只按 L1 或 SW1 停在中档不构成接管。** 此时遥控器只发出起立或趴下请求，程序仍在发送非零速度时机器人继续行走。要让行走中的机器人停下，按上述步骤接管，或按 H 急停。

**交还与趴下。**

- 交还：松开两根摇杆，将 SW1 拨回中档，机器人停稳后站立。程序须先调用 StopMove，再调用 EnterLocomotion，Move 才恢复受理。
- 趴下：在平地上完成接管并把 SW1 拨回中档后，按灭 L1。

## 6. 速度指令

Move 的参数：

| 字段 | 单位 | 含义 |
|---|---|---|
| `vx` | m/s | 前进速度，向前为正 |
| `vy` | m/s | 横移速度，向左为正 |
| `vyaw` | rad/s | 偏航角速度，逆时针（俯视）为正 |

- 速度在机身坐标系 `base_link` 中表达（x 朝前、y 朝左、z 朝上）。三个字段都须给出，且为有限数，否则返回 3204。
- 一次 Move 的有效期为 0.5 s。持续行走须周期调用，间隔小于 0.5 s 并留有余量（如每 0.1 s 一次）。
- 超出当前策略允许范围的速度被截断到范围之内，速度变化受加速度限制，不返回错误。范围随策略槽位而不同，例如部分策略不接受横移（`vy` 被截断为 0）。各槽位的配置见下表。
- 在运动以外的状态调用 Move 返回 4206，速度不会被保留到进入运动之后。

### 6.1 M7WA 和 M7WB 机型说明

`M7WA` 和 `M7WB` 在本版使用相同的指令范围，默认槽位为 0。以 GetState 的 `policy_slot` 核对当前槽位。下表为未触发额外限速时的指令范围，区间含两端。实机可达速度、制动距离和负载能力须另行验证。

| 策略槽位 | vx（m/s） | vy（m/s） | vyaw（rad/s） | 说明 |
|---|---|---|---|---|
| 槽位 0 | [-2.0, 2.0] | [-1.0, 1.0] | [-1.0, 1.0] | 默认 |
| 槽位 1 | [-0.5, 0.6] | [0.0, 0.0] | [-1.0, 1.0] | 不接受横移 |
| 槽位 2 | [-1.2, 1.2] | [-1.0, 1.0] | [-1.0, 1.0] | 前后对称 |
| 槽位 3 | [-2.0, 2.0] | [-1.0, 1.0] | [-1.0, 1.0] | 与 0 共用策略 |
| 槽位 4 | [-0.5, 0.6] | [0.0, 0.0] | [-1.0, 1.0] | 与 1 共用策略 |
| 槽位 5 | [-1.2, 1.2] | [-1.0, 1.0] | [-1.0, 1.0] | 与 2 共用策略 |
| 槽位 6 | [-2.0, 2.0] | [-1.0, 1.0] | [-1.0, 1.0] | 轮式配置，本阶段不验收轮足切换 |

三轴指令先限幅再限制变化率，前向、横向各为 2.5 m/s²，偏航为 2.5 rad/s²。该限制作用于策略输入，不能用来推算实机停车时间。应用使用默认步态。SwitchPolicy 只填写整数槽位号，例如 `{"policy_slot":0}`，先在待机状态选择并读回确认，示例见 6.2 节。

### 6.2 切换策略槽位

在待机状态下切换槽位并读回确认，机器人不起立、不运动：

1. 确认 `mode` 为 16、`error_code` 为 0，否则直接退出，不发送请求。
2. 调用 SwitchPolicy，参数为 `{"policy_slot":2}`。返回非 0 时按 2.2 节报告原因，不重试。
3. 限时（如 2 s）等待 `/lf/sportmodestate` 的 `policy_slot` 变为所选槽位。
4. 调用 GetState 核对 `policy_slot`，一致才报告成功。

应答或等待超时时报错退出，不重发 SwitchPolicy，由操作者核对当前槽位。

切换成功后，所选槽位在下次进入运动时生效，Move 的速度范围随之改为 6.1 节表中该槽位的范围。以槽位 0 换回默认策略。

## 7. 示例：导航速度桥接

本示例只依赖公开接口包 `zotorq_api`、`zotorq_msgs` 与 ROS 2 自带的 `geometry_msgs`。它订阅导航输出的 `nav/cmd_vel`，使机器人起立、进入运动，再以 Move 转发速度。保存为 `nav_bridge.py`，在已加载接口包环境的终端中运行：

```bash
python3 nav_bridge.py
```

导航一侧**不得发布 `/cmd_vel`**：它是机器人内部的速度通道，不经本文所述的受理与返回码。导航中所有输出速度的节点都改为发布 `nav/cmd_vel`。

| 情形 | 示例的处置 |
|---|---|
| 启动 | 机器人须在待机且无错误，否则退出；起立、进入运动后开始转发 |
| 超过 0.5 s 没有新速度 | 发零速，机器人停住并保持运动模式 |
| 速度超过 `LIMITS` | 截断。示例取较小值，按场地调整 |
| 遥控器接管、急停、机器人离开运动状态 | 打印原因并以退出码 1 结束，不再发送任何请求 |
| Ctrl+C | 停车、趴下后退出 |

示例会使机器人实际运动，运行时须有人手持开机的遥控器（5.1 节），开关位置与急停操作见 5.3 节。不要为它配置自动重启：它启动时会使待机的机器人起立。

```python
#!/usr/bin/env python3
"""导航速度桥接：订阅 nav/cmd_vel，以 /api/sport 的 Move 驱动机器人。"""
import json
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from zotorq_api import sport
from zotorq_api.srv import Call
from zotorq_msgs.msg import SportModeState as State

LIMITS = (0.3, 0.2, 0.5)  # vx、vy（m/s），vyaw（rad/s）
interrupted = False


class ControlLost(Exception):
    """控制权已不在本程序：不得再发送任何请求。"""


class Robot:

    def __init__(self, node):
        self.node = node
        self.state = None
        self.velocity, self.received = (0.0, 0.0, 0.0), 0.0
        self.request_id = 0
        self.client = node.create_client(Call, 'api/sport')
        node.create_subscription(
            State, 'lf/sportmodestate', lambda message: setattr(self, 'state', message),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(Twist, 'nav/cmd_vel', self.on_twist, 1)

    def on_twist(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(v) for v in values):
            values = (0.0, 0.0, 0.0)
        self.velocity = tuple(max(-m, min(m, v)) for v, m in zip(values, LIMITS))
        self.received = time.monotonic()

    def spin(self, seconds, until=lambda: False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not until():
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return until()

    def call(self, api, parameter=None):
        request = Call.Request()
        self.request_id += 1
        request.header.id = self.request_id
        request.header.api_id = int(api)
        request.parameter = '' if parameter is None else json.dumps(parameter)
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=1.0)
        if not future.done():
            self.client.remove_pending_request(future)
            raise RuntimeError(f'api_id {int(api)} 应答超时')
        return future.result().header.code

    def request(self, api):
        code = self.call(api)
        if code == int(sport.code.CALLER_LOCKED):
            raise ControlLost('遥控器已急停（4208），须由遥控器解除')
        if code != 0:
            raise RuntimeError(f'api_id {int(api)} 被拒绝，返回码 {code}')

    def wait(self, mode, progress=0.0):
        def done():
            return self.state.mode == State.MODE_PASSIVE or interrupted or (
                self.state.mode == mode and self.state.progress >= progress)
        if not self.spin(15.0, done):
            raise RuntimeError(f'等待 mode {mode} 超时，当前 {self.state.mode}')
        if self.state.mode == State.MODE_PASSIVE:
            raise ControlLost('机器人进入阻尼')

    def forward(self):
        while not interrupted:
            if self.state.mode != State.MODE_DEFAULT:
                raise ControlLost(f'机器人离开运动状态，mode {self.state.mode}')
            fresh = time.monotonic() - self.received < 0.5
            vx, vy, vyaw = self.velocity if fresh else (0.0, 0.0, 0.0)
            code = self.call(sport.api_id.MOVE, {'vx': vx, 'vy': vy, 'vyaw': vyaw})
            if code == int(sport.code.STATE_NOT_ALLOWED):
                raise ControlLost('Move 返回 4206：已被遥控器接管')
            if code == int(sport.code.CALLER_LOCKED):
                raise ControlLost('Move 返回 4208：遥控器已急停')
            if code != 0:
                raise RuntimeError(f'Move 被拒绝，返回码 {code}')
            self.spin(0.1)

    def hand_back(self):
        """停车并趴下。起立中不受理趴下，先等站稳。"""
        self.request(sport.api_id.STOP_MOVE)
        self.spin(15.0, lambda: self.state.mode != State.MODE_STAND_UP or self.state.progress >= 1.0)
        if self.state.mode in (State.MODE_STAND_UP, State.MODE_DEFAULT):
            self.request(sport.api_id.STAND_DOWN)
            self.spin(15.0, lambda: self.state.mode == State.MODE_STANDBY)


def on_sigint(signum, frame):
    global interrupted
    interrupted = True
    signal.signal(signal.SIGINT, signal.default_int_handler)  # 再次按下立即退出


def main():
    # rclpy 缺省的信号处理在 Ctrl+C 时关闭上下文，此后无法再调用服务交还机器人
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_sigint)
    node = rclpy.create_node('nav_bridge')
    if node.resolve_topic_name('nav/cmd_vel') == '/cmd_vel':
        print('速度话题不得为 /cmd_vel', file=sys.stderr)
        return 2
    robot = Robot(node)
    standing = False  # 只交还本程序起立的机器人
    result = 0
    try:
        if not robot.client.wait_for_service(5.0) or not robot.spin(5.0, lambda: robot.state):
            raise RuntimeError('未发现 /api/sport 或收不到运动状态')
        if robot.state.mode != State.MODE_STANDBY or robot.state.error_code != 0:
            raise RuntimeError(f'须从待机开始：mode {robot.state.mode}，'
                               f'error_code {robot.state.error_code}')
        robot.request(sport.api_id.STOP_MOVE)  # 确认此前已结束的遥控接管
        robot.request(sport.api_id.STAND_UP)
        standing = True
        robot.wait(State.MODE_STAND_UP, progress=1.0)
        if not interrupted:
            robot.request(sport.api_id.ENTER_LOCOMOTION)
            robot.wait(State.MODE_DEFAULT)
        if not interrupted:
            print('开始转发 nav/cmd_vel，按 Ctrl+C 停车并趴下', flush=True)
            robot.forward()
    except ControlLost as error:
        print(f'{error}。已停止发送，机器人由操作者处置', file=sys.stderr)
        standing, result = False, 1
    except RuntimeError as error:
        print(error, file=sys.stderr)
        result = 1
    finally:
        try:
            if standing:
                robot.hand_back()
        except (RuntimeError, ControlLost) as error:
            print(f'交还机器人失败：{error}', file=sys.stderr)
            result = 1
        finally:
            node.destroy_node()
            rclpy.shutdown()
    return result


if __name__ == '__main__':
    sys.exit(main())
```

## 8. 雷达与相机

话题、订阅要求与上装板配置见 1.1 节。本章只用 ROS 2 自带的消息与 tf2，不需要接口包。

### 8.1 坐标系与外参

| 数据 | `frame_id` | 坐标轴 |
|---|---|---|
| 前、后雷达点云 | `front_lidar`、`rear_lidar` | x 轴朝下，z 轴朝机身外侧（前雷达朝前，后雷达朝后） |
| 前、后相机的图像与内参 | `front_camera_color_optical_frame`、`rear_camera_color_optical_frame` | 光学坐标系：x 轴向右，y 轴向下，z 轴沿镜头朝向 |

- 各坐标系到机身 `base_link` 的变换由 `/tf_static` 给出，以 tf2 查询，不在应用中写死数值。
- 外参取结构设计值，未经标定。相机另有一项偏差：深度流关闭时，相机驱动把彩色坐标系放在按深度镜头给出的位置上，平移相差两个镜头的间距。雷达与图像融合前须自行标定。

### 8.2 消息内容

| 数据 | 内容 |
|---|---|
| 点云 | `sensor_msgs/msg/PointCloud2`，字段见下表。时间戳为该帧第一个点的时刻。不含无回波的点，每帧点数不固定，`width` 为 1，`height` 为点数 |
| 压缩图像 | `sensor_msgs/msg/CompressedImage`，数据为 JPEG，848×530，15 Hz |
| 内参 | `sensor_msgs/msg/CameraInfo`，与彩色图像同尺寸，内参矩阵与畸变系数由相机给出 |

点云的每个点占 26 字节，依次为下列字段。

| 字段 | 类型 | 说明 |
|---|---|---|
| `x`、`y`、`z` | float32 | 点在雷达坐标系中的坐标，单位 m |
| `intensity` | float32 | 反射强度，0 至 255 |
| `ring` | uint16 | 线号，即测得该点的激光通道的编号，0 至 95。0 对应的方向接近垂直于雷达 z 轴，编号越大越靠近 z 轴 |
| `timestamp` | float64 | 该点的测量时刻，Unix 时间，单位 s，与消息时间戳使用同一时钟 |

- 一帧点云的测量历时约 0.1 s。机器人移动时，建图与定位前应按 `timestamp` 补偿机器人在此期间的运动。
- `timestamp` 由主板收到雷达数据的时刻推算，各点不严格按时间先后排列，相邻两点的时刻可能倒退约 0.5 ms。算法要求按时间排列时，应先排序。
- 算法要求输入相对时间时，用 `timestamp` 减去消息时间戳。
- 各字段的数据类型不同，Python 程序用 `read_points` 读取；`read_points_numpy` 要求全部字段类型相同，用于此点云时会报错。

### 8.3 示例：读取一帧并换算到机身坐标系

程序订阅两台雷达与两台相机，各取一帧，打印点数、线号范围、单帧历时与安装位置，并把图像存为当前目录下的 JPEG 文件。保存为 `sensor_check.py`，在按 1.1 节配置好的终端中运行 `python3 sensor_check.py`。

```python
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data  # 可靠性为 best_effort
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

LIDARS = ('front_lidar', 'rear_lidar')
CAMERAS = ('front_camera', 'rear_camera')


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def collect(node, timeout_s):
    latest, wanted = {}, []

    def watch(msg_type, topic):
        wanted.append(topic)
        node.create_subscription(
            msg_type, topic, lambda msg: latest.__setitem__(topic, msg), qos_profile_sensor_data)

    for name in LIDARS:
        watch(PointCloud2, f'/{name}/points')
    for name in CAMERAS:
        watch(CompressedImage, f'/{name}/color/image_raw/compressed')
        watch(CameraInfo, f'/{name}/color/camera_info')

    buffer = Buffer()
    listener = TransformListener(buffer, node)  # 订阅 /tf 与 /tf_static
    frames = [*LIDARS, *(f'{name}_color_optical_frame' for name in CAMERAS)]
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(latest) == len(wanted) and all(
                buffer.can_transform('base_link', frame, Time()) for frame in frames):
            break
    missing = [topic for topic in wanted if topic not in latest]
    missing += [f'{f} 的坐标变换' for f in frames
                if not buffer.can_transform('base_link', f, Time())]
    listener.unregister()
    return latest, buffer, missing


def report(latest, buffer):
    for name in LIDARS:
        cloud = latest[f'/{name}/points']
        points = point_cloud2.read_points(cloud)  # 各字段类型不同，不能用 read_points_numpy
        xyz = np.stack([points['x'], points['y'], points['z']], axis=1)
        ring, stamp = points['ring'], points['timestamp']
        tf = buffer.lookup_transform('base_link', cloud.header.frame_id, Time()).transform
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        in_base = xyz @ rotation(tf.rotation).T + origin
        print(f'{name}: {len(in_base)} 点，线号 {ring.min()} ~ {ring.max()}，'
              f'单帧历时 {(stamp.max() - stamp.min()) * 1000:.1f} ms，安装位置 {origin.round(3)}，'
              f'机身坐标系下 x 范围 {in_base[:, 0].min():.2f} ~ {in_base[:, 0].max():.2f} m')
    for name in CAMERAS:
        image = latest[f'/{name}/color/image_raw/compressed']
        info = latest[f'/{name}/color/camera_info']
        with open(f'{name}.jpg', 'wb') as file:
            file.write(bytes(image.data))
        tf = buffer.lookup_transform('base_link', image.header.frame_id, Time()).transform
        p = tf.translation
        print(f'{name}: {info.width}×{info.height}，fx={info.k[0]:.1f} fy={info.k[4]:.1f}，'
              f'安装位置 [{p.x:.3f} {p.y:.3f} {p.z:.3f}]，已存 {name}.jpg')


def main():
    rclpy.init()
    node = rclpy.create_node('m7w_sensor_check')
    try:
        latest, buffer, missing = collect(node, timeout_s=10.0)
        if missing:
            print('未收到：' + '、'.join(missing), file=sys.stderr)
            return 1
        report(latest, buffer)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
```
