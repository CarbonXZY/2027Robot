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
`SkyBlockFsm`。每个状态对应一组四轴目标：

| 状态 | 中文 | 大臂 mm | 小臂 deg | 舵机 | 夹爪 mm |
| --- | --- | --- | --- | --- | --- |
| `kInit` | 收纳 | 0 | 90 | 0.46 | 0 |
| `kGuardBall` | 护球 | 340 | -22 | 0.46 | 0 |
| `kGripBall` | 夹球 | 340 | -22 | 0.46 | 35 |
| `kLiftBall` | 抬球 | 340 | 45 | 0.46 | 35 |
| `kPrepareSky` | 预备夹天空 | 0 | -22 | 0.46 | 0 |
| `kGripSky` | 夹天空 | 0 | -22 | 0.46 | 15 |
| `kLiftSky` | 抬天空 | 340 | -22 | 0.46 | 15 |
| `kReleaseSky` | 放天空 | 340 | -22 | 0.46 | 0 |

- 舵机所有状态都放在安全位 **0.46**；固件 `Wrist_Safe_Position` 目前仍是 0.5，
  如需上电初始位也一致，需要同步修改固件。
- 夹爪约定：**0 = 张开，15/35 = 夹紧位，数值越大越闭合**。
- 表中的数值在 `sky_block_system.hpp` 里用命名常量集中定义
  （`kBigArmStowMm`、`kBigArmExtendMm`、`kSmallArmStowDeg`、`kGripperBallMm` 等），
  四个目标数组都引用这些常量；调姿态时只改常量即可。

### 动作 -> 状态序列

当前每个动作只走一步（直接到某个姿态），动作到状态的映射在
`SkyBlockController::kActionPlan` 表里：

| 动作 | 目标状态 |
| --- | --- |
| INIT | `kInit` |
| GUARD_BALL | `kGuardBall` |
| GRIP_BALL | `kGripBall` |
| LIFT_BALL | `kLiftBall` |
| PREPARE_SKY | `kPrepareSky` |
| GRIP_SKY | `kGripSky` |
| LIFT_SKY | `kLiftSky` |
| RELEASE_SKY | `kReleaseSky` |

FSM 按 `kActionPlan[action][plan_index_]` 驱动，当前 `kActionPlanLength` 全为 1。
后续要做组合动作（例如「取球」= 护球 → 夹球 → 抬球），只需在 `SkyBlockAction`
里加动作、在表里填多个状态并把长度改成 3，FSM 和控制器逻辑不用改。

- 单步动作不限制起始状态：空闲时允许请求任意姿态，由上层保证顺序。
- 动作执行期间 `busy_` 为真，新的 goal 一律拒绝。
- 动作超时后会清掉 `action_status_`，FSM 停在当前姿态。
- 初始状态为 `kInit`，控制器激活后会立即把机构驱动到收纳位。

## 到位判定

| 判断 | 条件 |
| --- | --- |
| 大臂 | 位置误差 ≤ 3mm、速度 ≤ 5mm/s，连续保持 200ms |
| 小臂 | 位置误差 ≤ 2°、速度 ≤ 5°/s，连续保持 200ms |
| 夹爪张开 | 位置误差 ≤ 3mm、速度 ≤ 5mm/s，连续保持 150ms |
| 夹爪夹紧 | **只按 800ms 时间判定**（夹住物体时位置到不了目标） |
| 腕部 | **只按 600ms 延时判定**（舵机无反馈） |

- `kGripBall`、`kGripSky` 只判夹爪夹紧时间 + 腕部；其余状态判大臂 + 小臂 + 腕部，
  张开类状态再加夹爪张开到位。
- 阈值和稳定时间直接写在头文件里，不走 YAML 参数。

## 动作接口

| 项目 | 内容 |
| --- | --- |
| Action 名 | `/sky_block/command` |
| 类型 | `sky_block_msgs/action/Command` |
| Goal | `uint8 status`：`INIT=0`、`GUARD_BALL=1`、`GRIP_BALL=2`、`LIFT_BALL=3`、`PREPARE_SKY=4`、`GRIP_SKY=5`、`LIFT_SKY=6`、`RELEASE_SKY=7` |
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
ros2 action send_goal /sky_block/command sky_block_msgs/action/Command "{status: 0}"
```

终端调试脚本（启动后按编号输入）：

```bash
source install/setup.bash
python3 test/sky_block_keyboard_demo.py
```

菜单：`1` 收纳、`2` 护球、`3` 夹球、`4` 抬球、`5` 预备夹天空、`6` 夹天空、
`7` 抬天空、`8` 放天空、`0` 退出。

## 注意

- **标定**：固件上电自动标定三轴；标定完成前上行反馈恒为 0，且没有标定状态上报。
  上位机不做标定门控。`kInit` 的大臂为 0，但小臂 90 非 0，标定期间反馈全 0 时不会
  被误判到位；小臂目标非 0 也规避了固件“目标变化 >0.1 才下发”的死区。
- **夹爪 0 端语义**：当前按 0 = 张开、15/35 = 夹紧位处理，实机确认；方向相反时把
  各状态的夹爪值整体对调即可。
- **腕部无反馈**：状态接口里的腕部位置只是指令镜像，堵转/断线无法发现，只能靠延时和
  动作超时兜底。
- **发送依赖腿**：`Task::TaskLoop()` 只在 `LegSystem::write()` 里调用；腿硬件未加载时，
  天空方块的帧不会发出去。
- **掉线行为**：上位机与 MCU 断链时控制器冻结；固件侧保持最后一帧目标，不会自动停或回零。
