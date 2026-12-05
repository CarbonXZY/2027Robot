# 天空机构模块（Module::Sky）

本模块控制 **二连杆臂 + 腕部差动** 的夹取机构，用于抓取天空方块。

- **elbow**：一台 C620，独立驱动大臂。
- **wrist_l / wrist_r**：两台 C610，差动合成腕部的 pitch 与 yaw。
- **pitch** 由两台腕电机**同向**旋转合成，**yaw** 由两台**反向**旋转合成。

模块不做速度规划、不使用插值器：`SetTarget()` 下发的关节目标每拍直接换算成电机位置目标，交给电机自身的位置环；速度只通过位置环的输出限幅来约束。

实现见 [mod_sky.h](mod_sky.h) / [mod_sky.cpp](mod_sky.cpp)。

---

## 1. 角度约定

| 量 | 含义 | 零点 | 正方向 |
|---|---|---|---|
| `elbow_global` | 大臂相对水平面的绝对角 | 水平 | 向上 |
| `pitch_local` | 前臂与大臂**延长线**的夹角（腕部关节角） | 共线 | 向上 |
| `pitch_global` | 前臂相对水平面的绝对角 | 水平 | 向上 |
| `yaw_relative` | 末端绕前臂轴的相对转角 | 找零姿态 | 右手系 |

其中：

```text
pitch_global = elbow_global + pitch_local
```

这一点决定了 `pitch_global` 是**绝对角**：

- 肘部转动时，即使腕部电机不动，`pitch_global` 也会变化；
- 因此下发 `pitch_global` 目标后，肘部一动，腕部目标会自动反向补偿，保持末端朝向。

`yaw_relative` 是**相对角**，没有绝对零点：

- 零点就是找零完成后的姿态（此时 `q_l = q_r = 0`）；
- 连续多圈累加，**不做 [-π, π] 归一化**；
- 行程只受 `SetYawLimit(min, max)` 约束（线缆允许的缠绕量）。

各空间：

| 空间 | 物理量 | 维数 | 代码载体 |
|---|---|---|---|
| 关节空间 | `elbow_global`、`pitch_global`、`yaw_relative` | 3 | `Joint target_` / `Joint now_` |
| 电机空间 | 3 台电机的输出轴转角 θ（rad） | 3 | `MotorGroup`、`offset_[]`、`target_motor_angle_[]` |

---

## 2. 映射关系

`Mechanical` 里每个电机一个**带符号的减速比** `R_i`：

- 单位是 **电机输出轴 rad / 关节 rad**；
- 负号表示该电机正转对应关节负方向；
- 设备层的 `gearbox_rate` 已在电机构造时除过，这里只表示额外传动比，若构造参数已给对则填 ±1。

记 `θ_i` 为 `GetNowAngle()`，`o_i` 为 `offset_[i]`。

**正解（`MotorToJoint`）**

```text
q_i         = (θ_i - o_i) / R_i
elbow       = q_e
pitch_local = q_l + q_r
pitch       = elbow + pitch_local
yaw         = q_l - q_r
```

**逆解（`JointToMotor`）**

```text
pitch_local = pitch - elbow
q_e = elbow
q_l = (pitch_local + yaw) / 2
q_r = (pitch_local - yaw) / 2
θ_i = o_i + R_i · q_i
```

这两段是**唯一**出现减速比与差动关系的地方，其它代码（限幅、重力、找零）都不许重算。

---

## 3. 代码组织

```text
User/Module/Sky/
├── mod_sky.h / mod_sky.cpp   模块本体
└── README.md                 本文档
```

依赖：

| 组件 | 位置 | 作用 |
|---|---|---|
| `Device::MotorDjiC620` | `User/Device/dvc_motor_dji.*` | elbow：位置环 + 速度环、CAN、掉线检测、堵转校准 |
| `Device::MotorDjiC610` | 同上 | wrist：位置/速度/电流级联、堵转校准 |
| `Driver::MathConstrain` | `User/Driver/drv_math.h` | 目标与输出限幅 |

`Module::Sky` 内部持有：

```text
motor_group_           三台电机
mechanical_            带符号减速比
offset_[3]             找零偏移 + 零点平移
target_ / now_         关节目标 / 关节反馈
initial_angle_         找零姿态对应的关节角
target_motor_angle_[3] 逆解得到的电机位置目标
gravity_kff_[2]        重力补偿增益（elbow / pitch）
gravity_current_[3]    实际下发的重力前馈电流
limit_[3]              关节限位（elbow / q_l / q_r）
yaw_limit_             yaw 线缆限位
speed_max_             关节角速度上限
homing_ / homing_done_ 找零参数与进度
status_                状态机
```

---

## 4. 1ms 控制流程

```text
TimCalculatePeriodElapsedCallback()
        │
        ├─ ParamValidation()   机械参数/找零参数/限位校验, 目标夹紧
        ├─ FiniteStateMachine()
        │     kInit → kCalibrate → kRunning
        │                  └────→ kError
        └─ 三台电机 Calculate()   (kInit 阶段直接 return)
```

`kRunning` 中：

```text
UpdateData()          三台 GetNowAngle() → MotorToJoint() → now_
CalculateGravityComp()  cos(绝对角) → 三台前馈电流
CalculateOutput()      target_ → JointToMotor() → target_motor_angle_
LimitOutput()          pid_position.SetOutMax() 限制速度目标
OutputToMotor()        每拍写前馈电流 + 位置目标
```

由于不做规划，`SetTarget()` 是**立即生效**的：目标突变会直接体现为位置环的大误差。实际使用时靠两件事保证平稳：

- `SetSpeedMax()` 限制位置环输出的速度目标；
- 上位机侧自己做增量或限速。

---

## 5. 状态机与找零

| 状态 | 行为 |
|---|---|
| `kInit` | 等待三台电机 `GetStatus() == kEnable`；不输出、不调用 `Calculate()` |
| `kCalibrate` | elbow 独立找限位；腕部两台整组按 pitch 找限位 |
| `kRunning` | 正常跟踪关节目标 |
| `kError` | 锁存；以当前位置保持，只保留重力前馈 |

```text
                 Init()
   kInit ───────────────────────► kCalibrate
     │                                │
     │ 三台都 kEnable                 │ elbow 完成 且 腕部整组完成
     ▼                                ▼
 （等待，不输出）                  kRunning
                                      │
                                      │ 找零中任意电机掉线 / 参数非法
                                      ▼
                                   kError
```

### 5.1 elbow

照 Leg 的做法：切速度环 → 低速顶硬限位 → `Calibrate` 判定堵转 → 记录 `offset_` → 立即切回位置环保持。

### 5.2 腕部（必须整组动）

腕部两台电机的**差动**意味着：

- 两台同向、同速旋转 → 只产生 **pitch**；
- 两台反向旋转 → 只产生 **yaw**；
- 只动一台 → 纯 yaw。

而 **yaw 没有机械限位**，所以：

> 找零时两台腕电机必须每拍同时驱动，任一台判定堵转就两台一起停，绝不能让另一台继续单独转。

具体做法（`HomingStep()`）：

```text
q̇_l = q̇_r = pitch_speed / 2
motion_value_l = R_l · pitch_speed / 2
motion_value_r = R_r · pitch_speed / 2
```

`pitch_speed` 的符号由用户按"往哪个方向顶下限位"填写，电机正反转由 `R_l` / `R_r` 自动决定。若两台的符号相反，它们物理上就是反向转，这正是差动产生纯 pitch 所需。

每拍对两台都调用 `Calibrate`，只要 `done_l || done_r`：

```text
offset_[l] = done_l ? 返回值 : 当前角度
offset_[r] = done_r ? 返回值 : 当前角度
两台一起切回位置环保持
```

pitch 被硬限位挡住时整个腕部输出无法继续运动，所以两台当前姿态都是下限位姿态。停下后 `q_l = q_r = 0`，`yaw_relative` 的零点就定义在这里。

### 5.3 进入运行时的零点平移

`initial_angle_` 表示**找零姿态对应的关节角**（默认全 0，即限位处就是零点）。`EnterRunning()` 里直接平移 `offset_`：

```text
offset_e -= initial_angle.elbow_global · R_e

pitch_local_init = initial_angle.pitch_global - initial_angle.elbow_global
offset_l -= (pitch_local_init / 2) · R_l
offset_r -= (pitch_local_init / 2) · R_r
```

yaw 不平移——它的零点就是找零姿态。

平移后 `now_ == initial_angle_`，随后 `target_ = now_`，所以进入 `kRunning` 的第一拍是"保持当前姿态"，不会因为目标全 0 而突然回位。

> `GetNow()` / `GetTarget()` 只有 `kRunning` 之后才有意义。

---

## 6. 重力补偿

只作用于 elbow 与 pitch（yaw 绕前臂轴，不承重）。

```text
i_elbow = kff[0] · cos(elbow_global) · sign(R_e)
i_pitch = kff[1] · cos(pitch_global)
i_l = i_pitch / 2 · sign(R_l)
i_r = i_pitch / 2 · sign(R_r)
```

- 角度约定 0 = 水平、向上为正，所以 `cos(绝对角)` 在水平处最大、竖直处为零，与重力矩一致；
- pitch 的重力矩由两台腕电机各承担一半；
- 乘 `sign(R_i)` 是因为关节力矩到电机电流的方向由装配方向决定；
- `kff` 直接按**电机侧电流**（A）整定，不再除减速比。

用 `SetGravityKff(0, ...)` / `SetGravityKff(1, ...)` 设置，默认 0。

---

## 7. 限速与限位

`LimitOutput()` **只限位置环的输出**（即速度目标），速度环本身不限：

```text
位置环 out_max（电机输出轴 rad/s）：
  elbow  = |speed_max.elbow| · |R_e|
  wrist  = 0.5 · (|speed_max.pitch| + |speed_max.yaw|) · |R_wrist|
```

腕部单台最坏情况下同时承担 pitch 和 yaw 的一半，所以上限取两者之和的一半。

`SetLimit()` / `SetYawLimit()` 的限位按**每台电机自己的关节角**配置，与 `GetNow()` / `SetTarget()` 同一坐标系，不做平移：

| 接口 | 关节量 | 说明 |
|---|---|---|
| `SetLimit(0, ...)` | `elbow_global` | 大臂自己的关节角 |
| `SetLimit(1, ...)` | `q_l` | wrist_l 自己的关节角 |
| `SetLimit(2, ...)` | `q_r` | wrist_r 自己的关节角 |
| `SetYawLimit(...)` | `yaw_relative` | 线缆允许的缠绕量 |

每拍先夹 elbow，再夹 yaw，然后逆解到两个腕关节自身的角度、各自夹紧，最后回写可达的 pitch/yaw：

```text
pitch_local = pitch_global - elbow_global
q_l = (pitch_local + yaw) / 2        → 夹到 limit_[1]
q_r = (pitch_local - yaw) / 2        → 夹到 limit_[2]
pitch_global = elbow_global + q_l + q_r
yaw          = q_l - q_r
```

为什么不能把限位加在 `pitch_local` 上：

- `pitch_local = q_l + q_r` 只是合成量。合成量在范围内，不代表单个关节在范围内，尤其 `yaw ≠ 0` 时一个加、一个减；
- 在 `(pitch, yaw)` 平面上，两个腕关节各自的限位是一个**旋转 45° 的平行四边形**，一个标量 pitch 限位表达不了。

注意：

- 起始姿态下 `q_l = q_r = (initial_angle.pitch_global - initial_angle.elbow_global) / 2`。以默认 `initial_angle.pitch_global = -π/2` 为例是 **-π/4**，配置的 `limit_[1]/[2]` 必须包含它，否则进入 `kRunning` 第一拍就会被夹住并跳一下。
- 肘部走到超过腕部补偿能力的位置时，腕部会停在自己的限位，绝对 pitch 不再跟踪目标。这是机械必然，不是限位写错。

---

## 8. 使用示例

### 8.1 实例与参数

```cpp
#include "Sky/mod_sky.h"
#include "dvc_motor_instances.h"

// 带符号减速比: 电机输出轴 rad / 关节 rad, 设备层 gearbox_rate 之外的部分
Module::Sky::Mechanical g_sky_mechanical = {
    .elbow   = 1.0f,
    .wrist_l = 1.0f,
    .wrist_r = -1.0f,
};

Module::Sky::MotorGroup g_sky_motors = {
    .motor_elbow   = &Device::g_motor.sky_elbow,
    .motor_wrist_l = &Device::g_motor.sky_wrist_l,
    .motor_wrist_r = &Device::g_motor.sky_wrist_r,
};

// 机械参数在构造时固定
Module::Sky g_sky(g_sky_motors, g_sky_mechanical);
```

### 8.2 初始化

```cpp
void TaskInit()
{
    Module::Sky::Homing homing = {
        .elbow_speed           = -0.2f,  // 关节角速度 rad/s, 负 = 向下
        .elbow_speed_threshold = 0.02f,  // 关节角速度 rad/s
        .pitch_speed           = -0.3f,
        .pitch_speed_threshold = 0.02f,
        .debounce_ms           = 100,
    };

    g_sky.Init(homing);          // 进入 kInit, 等电机在线后自动找零

    // 找零姿态对应的关节角, 按机械限位实际位置填写
    g_sky.SetInitialAngle({
        .elbow_global = 0.0f,
        .pitch_global = 0.0f,
        .yaw_relative = 0.0f,
    });

    g_sky.SetLimit(0, -1.2f, 1.2f);      // elbow_global
    g_sky.SetLimit(1, -0.785f, 1.2f);    // wrist_l 关节角, 下限必须包含起始的 -π/4
    g_sky.SetLimit(2, -0.785f, 1.2f);    // wrist_r 关节角
    g_sky.SetYawLimit(-1.5f, 1.5f);      // yaw 线缆

    g_sky.SetSpeedMax({
        .elbow_global = 2.0f,
        .pitch_global = 2.0f,
        .yaw_relative = 2.0f,
    });

    g_sky.SetGravityKff(0, 0.0f);     // 先 0, 实测后再加
    g_sky.SetGravityKff(1, 0.0f);

    // Cancel 回调里需要把三台电机的 CAN 接收转发进来
    Driver::FdcanInit(&hfdcan2, Task::Fdcan2Callback);
}

void Tim1msCallback()
{
    g_sky.TimCalculatePeriodElapsedCallback();
}

void Tim100msCallback()
{
    g_sky.Tim100msAlivePeriodElapsedCallback();
}
```

### 8.3 设置目标与读取反馈

```cpp
// 三个量同时给: elbow 绝对角 / pitch 绝对角 / yaw 相对角, 单位 rad
g_sky.SetTarget(0.6f, 0.2f, 0.0f);

// 也可以单独改
g_sky.SetTargetElbow(0.7f);
g_sky.SetTargetPitch(0.1f);   // 绝对 pitch; 此时腕部会自动补偿肘部变化
g_sky.SetTargetYaw(0.3f);

Module::Sky::Joint now = g_sky.GetNow();
float elbow = now.elbow_global;
float pitch = now.pitch_global;
float yaw   = now.yaw_relative;

if (g_sky.GetStatus() == Module::Sky::Status::kRunning) { /* 可以下发目标 */ }
```

---

## 9. 上机调试建议

1. **先对符号**：电机装好但机构空载时，手动转动大臂/腕部，观察 `GetNow()` 的变化方向是否与约定一致。`Mechanical` 里的符号错了最难查，因为正逆解是对称的，闭环看起来仍然"能走"，只是方向反了。
2. **找零方向一次只改一个**：先确认 `elbow_speed` 的符号能把大臂往限位推；再确认 `pitch_speed` 能把 pitch 往下压。腕部找零时观察两台电机是否**同时**停下，若一台先动、另一台后动，检查 `wrist_l/wrist_r` 的符号是否写反。
3. **初跑把 `SetSpeedMax` 调小**（如 0.5 rad/s）、目标行程设短，确认三个关节方向正确后再逐步放开。
4. **`initial_angle_` 要在找零后测量**：找零完成后读一次 `GetNow()`，把读到的值填回 `SetInitialAngle()`，这样零点才和机械姿态对齐。
5. **重力补偿最后调**：先把 `kff` 全设 0 跑通方向和限位，再按"水平位置需要多少电流才能停住"整定 `kff`，最后在竖直位置复核。
6. **yaw 没有机械限位**：任何时候都不要单独驱动一台腕电机；yaw 的行程要写进 `SetYawLimit()`，腕部两个关节的行程写进 `SetLimit(1/2, ...)`，不要依赖合成量。

---

## 10. 尚未实现

- 上位机通信层（`SkyTx` 目前是空结构，没有 `SkyInteract`）；
- 任务/`MotorInstances` 接线；
- 速度规划与插值（当前完全依赖电机位置环）。
