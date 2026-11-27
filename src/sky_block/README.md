# sky_block

天空方块机构的 `ros2_control` 硬件接口与自定义控制器。机构有四个控制轴：

| 轴 | 执行器 | 单位 | 说明 |
| --- | --- | --- | --- |
| 大臂 | C610 + 直线传动 | mm | 0 ~ 390 |
| 小臂 | C620 | deg | -60 ~ 150，0 为水平 |
| 腕部 | DS 舵机 | 归一化 0 ~ 1 | 开环，无反馈 |
| 夹爪 | C610 | mm | 0 ~ 60 |

硬件接口通过 `shared_package` 的全局 `CommunicationInterface`
（`Middleware::g_usb_communication_interface`）与下位机 MCU 收发，整个机构是线上的一帧。

## 结构

```
sky_block/
├── sky_block_plugin.xml                    # pluginlib 插件描述（硬件 + 控制器两条）
├── include/sky_block/sky_block_system.hpp  # 收发结构体、枚举、硬件层/控制器/FSM 声明
├── src/sky_block_system.cpp                # 硬件层 + 控制器 + 状态机实现
├── config/sky_block_controller.yaml        # 控制器参数
└── README.md
```

整机 URDF（含 4 个 joint 与本包的 `<ros2_control>` 标签）在 `robot` 包里。

## 数据收发

`sky_block_system.hpp` 里声明了两个定长结构体：

```cpp
#pragma pack(push, 1)
// 下行：四轴目标
struct SkyBlockTx {
    float big_arm_target_mm;
    float small_arm_target_deg;
    float wrist_target;
    float gripper_target_mm;
};

// 上行：三路电机反馈（腕部舵机没有反馈）
struct SkyBlockRx {
    Device::MotorFeedbackFrame big_arm;    // velocity mm/s, position mm
    Device::MotorFeedbackFrame small_arm;  // velocity deg/s, position deg
    Device::MotorFeedbackFrame gripper;    // velocity mm/s, position mm
};
#pragma pack(pop)
```

`Device::MotorFeedbackFrame` 定义在 `shared_package/Device/motor_base.hpp`，
字段顺序是 `velocity` 在前、`position` 在后。

| 方向 | 帧 id | 载荷 | 线上长度 |
| --- | --- | --- | --- |
| 下行 tx | `CommFrameId::kSkyBlock`（=4） | `SkyBlockTx` | 16 + 3 = 19 字节 |
| 上行 rx | 同上 | `SkyBlockRx` | 24 + 3 = 27 字节 |

- `on_configure()` 里把两个结构体注册到全局中间件，并在 `on_init()` 里按名称校验
  4 个 joint。
- `write()` 只把命令接口的目标夹紧后写进 `tx_buffer_`，**不发送**；`Send()` 由
  `LegSystem::write()` 里的 `Task::TaskLoop()` 每拍统一触发，所有已注册的帧一起打包。
- `read()` 只把 `rx_buffer_` 刷进状态接口，不做 I/O。腕部没有反馈，
  `position` 镜像最近一次下发的 `tx_buffer_.wrist_target`，`velocity` 恒为 0。
- 结构体带 `#pragma pack(1)` 和 `static_assert`，布局必须与固件逐字节一致。

帧 id 取自 `shared_package/Middleware/mid_config.h` 的 `CommFrameId::kSkyBlock`，
需与下位机固件约定一致。

## 关节与接口

URDF 里声明 4 个 joint，`joint_state_broadcaster` 会把它们发布到 `/joint_states`：

| joint | 类型 | command | state | 接口单位 |
| --- | --- | --- | --- | --- |
| `sky_block_big_arm_joint` | prismatic | position | position / velocity | mm, mm/s |
| `sky_block_small_arm_joint` | revolute | position | position / velocity | deg, deg/s |
| `sky_block_wrist_joint` | revolute | position | position / velocity | 0~1, 恒 0 |
| `sky_block_gripper_joint` | prismatic | position | position / velocity | mm, mm/s |

接口数值沿用固件原生单位（mm / deg / 归一化），URDF 的 joint 类型与 `<limit>`
只是建模元数据，ros2_control 和 `joint_state_broadcaster` 不做单位换算。
后续如需可视化或接 MoveIt，应在硬件层增加到 SI 单位的转换。

## 控制器与状态机

`SkyBlockController` 认领上述 4 个 joint 的接口，在 100Hz 的 `update()` 里跑
`SkyBlockFsm`。每个状态对应一组四轴目标，动作由若干状态串联：

| 状态 | 大臂 mm | 小臂 deg | 腕 | 夹爪 mm | 说明 |
| --- | --- | --- | --- | --- | --- |
| `kInit` | 30 | 10 | 0.5 | 0 | 收纳/安全位 |
| `kPickApproach` | 120 | 40 | 0.5 | 60 | 取块：到抓取姿态，夹爪张开 |
| `kPickClose` | 120 | 40 | 0.5 | 0 | 取块：夹紧 |
| `kPickLift` | 260 | 70 | 0.5 | 0 | 取块：抬离 |
| `kPlaceApproach` | 180 | -20 | 0.5 | 0 | 放块：到放置姿态 |
| `kPlaceOpen` | 180 | -20 | 0.5 | 60 | 放块：松开 |
| `kPlaceRetract` | 260 | 70 | 0.5 | 60 | 放块：抬离 |

> 表中的目标值是当前占位值，需实机示教后回填到
> `sky_block_system.hpp` 的四个目标数组。夹爪 0 / 60 哪端是夹紧取决于
> `kGripperZeroIsOpen`，当前按 `0=夹紧、60=张开` 处理，实机确认后只需改这一个开关。

动作与状态序列：

| 动作 | 允许的起始状态 | 序列 | 结束状态 |
| --- | --- | --- | --- |
| PICKUP | `kInit`、`kPlaceRetract` | kPickApproach → kPickClose → kPickLift | `kPickLift` |
| PLACE | `kPickLift` | kPlaceApproach → kPlaceOpen → kPlaceRetract | `kPlaceRetract` |
| HOME | 任意空闲状态 | → kInit | `kInit` |

- 动作执行期间 `busy_` 为真，新的 goal 一律拒绝；HOME 也不能中途抢占当前动作。
  动作超时后 `busy_` 释放，此时发 HOME 可以把机构拉回收纳位。
- 每个序列状态都检查 `action_status_` 是否仍匹配；超时清掉动作后，状态机停在当前段目标，
  不会继续往下一段推进。
- 初始状态为 `kInit`，控制器激活后会立即把机构驱动到收纳位。

## 到位判定

| 判断 | 条件 |
| --- | --- |
| 大臂 | 位置误差 ≤ 3mm、速度 ≤ 5mm/s，连续保持 200ms |
| 小臂 | 位置误差 ≤ 2°、速度 ≤ 5°/s，连续保持 200ms |
| 夹爪张开 | 位置误差 ≤ 3mm、速度 ≤ 5mm/s，连续保持 150ms |
| 夹爪夹紧 | **只按 800ms 时间判定**（夹住方块时位置到不了目标） |
| 腕部 | **只按 600ms 延时判定**（舵机无反馈） |

- `kInit`、`kPickLift`、`kPlaceApproach`、`kPlaceRetract` 不判夹爪：`kInit` 的夹爪目标
  是夹紧，若此时手里有块则永远到不了闭合位。
- 阈值和稳定时间直接写在头文件里，不走 YAML 参数。

## 动作接口

| 项目 | 内容 |
| --- | --- |
| Action 名 | `/sky_block/command` |
| 类型 | `sky_block_msgs/action/Command` |
| Goal | `uint8 status`：`PICKUP=0`、`PLACE=1`、`HOME=2` |
| Result | `bool success`、`string message`（`done` / `timeout`） |
| Feedback | 无 |

动作整体超时 20s。上行三轴状态通过 `/joint_states` 获取，不额外提供反馈段。

## 参数

`config/sky_block_controller.yaml` 只有 6 个参数：

```yaml
sky_block_controller:
  ros__parameters:
    big_arm_joint: sky_block_big_arm_joint
    small_arm_joint: sky_block_small_arm_joint
    wrist_joint: sky_block_wrist_joint
    gripper_joint: sky_block_gripper_joint
    action_name: /sky_block/command
    command_timeout: 20.0
```

由 `robot.launch` 里的 spawner 通过 `--param-file` 在 `on_init()` 前注入。
参数只在 `on_init()` 读一次，运行中修改不会热生效。

## 构建 / 运行

```bash
cd ~/2027Robot
colcon build --symlink-install
source install/setup.bash
ros2 launch robot robot.launch
```

手动发一个动作：

```bash
ros2 action send_goal /sky_block/command sky_block_msgs/action/Command "{status: 2}"
```

终端调试脚本（启动后按编号输入）：

```bash
source install/setup.bash
python3 test/sky_block_keyboard_demo.py
```

菜单：`1` 取块、`2` 放块、`3` 回收纳位、`0` 退出。

## 注意

- **标定**：固件上电自动标定三轴；标定完成前上行反馈恒为 0，且没有标定状态上报。
  上位机不做标定门控，所以所有状态的大臂/小臂目标都取非 0，避免“反馈全 0”被误判到位。
  `kInit` 的小臂目标也故意取非 0，规避固件“目标变化 >0.1 才下发”的死区。
- **腕部无反馈**：状态接口里的腕部位置只是指令镜像，堵转/断线无法发现，只能靠延时和
  动作超时兜底。
- **发送依赖腿**：`Task::TaskLoop()` 只在 `LegSystem::write()` 里调用；腿硬件未加载时，
  天空方块的帧不会发出去。
- **掉线行为**：上位机与 MCU 断链时控制器冻结；固件侧保持最后一帧目标，不会自动停或回零。
