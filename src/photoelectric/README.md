# photoelectric —— 光电开关 ros2_control SensorInterface + Broadcaster

下位机 4 路光电开关（0/1）的 ros2_control 只读硬件接口，并转发成 ROS 话题。

本包只提供插件与配置；**URDF 和 launch 属于 bringup 层**（放在 `robot` 包），
不放在设备包里。

## 数据流

```
MCU ──USB-CDC── CommunicationInterface ── kPhotoelectric 帧（仅接收，id=6）
                     │
                     └─ PhotoelectricSystem::read() ── state interface: photoelectric/sw0..sw3
                                                              │
                                                PhotoelectricBroadcaster::update()
                                                              │
                                           /photoelectric/state (std_msgs/UInt8MultiArray)
```

- 帧 id：`Middleware::CommFrameId::kPhotoelectric = 6`（见 `shared_package/Middleware/mid_config.h`）。
- 帧载荷：`uint8_t switches`（1 字节位掩码，bit0..bit3 依次对应第 1..4 路，
  高位保留填 0；1 = 遮挡/触发，0 = 未遮挡），**必须与下位机固件一致**。
- 只收不发：`Register` 时 tx 传 `nullptr`、tx_size 传 0。
- `PhotoelectricSystem::read()` 把位掩码拆成 4 路，state interface 只有 0/1 两种取值。
- 链路判活与发送由 `LegSystem::write()` 里的 `Task::TaskLoop()` 统一驱动，
  光电包本身不调用，避免同一拍重复发送。

## 话题

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/photoelectric/state` | `std_msgs/msg/UInt8MultiArray` | `data[i]` 为第 i 路 0/1，固定 4 个元素；下位机断链时静默不发布 |

> 断链判断复用 `Task::g_mcu_alive`，它依赖整机 launch 下 leg 等 system 组件的
> `write()` 在跑 `Task::TaskLoop()`。只单独起光电包做单包测试时，话题会一直静默。

## 接入 bringup

整机 URDF 里加入这一段（`sensor` 名要和广播器的 `sensor_name` 参数一致，
`state_interface` 数量必须等于包内的 `kSwitchCount = 4`）：

```xml
<ros2_control name="PhotoelectricSystem" type="sensor">
  <hardware>
    <plugin>photoelectric/PhotoelectricSystem</plugin>
  </hardware>

  <sensor name="photoelectric">
    <state_interface name="sw0"/>
    <state_interface name="sw1"/>
    <state_interface name="sw2"/>
    <state_interface name="sw3"/>
  </sensor>
</ros2_control>
```

launch 里 spawn 广播器（`ros2_control_node` 的 `update_rate` 为 100Hz）：

```xml
<node pkg="controller_manager" exec="spawner" output="screen"
      args="photoelectric_broadcaster --controller-type photoelectric/PhotoelectricBroadcaster --param-file $(find-pkg-share photoelectric)/config/photoelectric_controller.yaml"/>
```

广播器参数见 `config/photoelectric_controller.yaml`（`sensor_name`、`topic`）。

## 插件

两个插件编译在同一个库 `photoelectric_hardware` 里，由同一个 `photoelectric_plugin.xml`
分别向 `hardware_interface` 和 `controller_interface` 注册（与现有设备包一致）。

| 插件名 | 类型 | 基类 |
| --- | --- | --- |
| `photoelectric/PhotoelectricSystem` | `photoelectric::PhotoelectricSystem` | `hardware_interface::SensorInterface` |
| `photoelectric/PhotoelectricBroadcaster` | `photoelectric::PhotoelectricBroadcaster` | `controller_interface::ControllerInterface` |
