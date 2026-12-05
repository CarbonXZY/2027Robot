# 腿控目标跟踪器重写计划（EMA + 加速度限幅 + 速度上限 + 速度前馈）

本文档面向执行 Agent。按顺序执行，不要跳步，不要做文档之外的改动。

---

## 0. 总则

1. **遇到文档没覆盖的情况，停下来向用户提问，不要猜。** 尤其是：找不到构建系统入口、发现文档点名要删除的符号在 `mod_leg.*` 以外还有调用、编译报错与本改动无关。
2. **只改被要求改的。** 发现无关问题只在最终汇报里提一句，不要动。
3. **代码风格**：C++17，Allman 大括号；Google 命名（类/函数 CamelCase，变量 snake_case，成员变量尾部下划线，常量 `kCamelCase`）。注释用中文，与 `mod_leg.*` 现有风格一致。
4. **新增代码不加文档未要求的功能、抽象层、可配置项。**

---

## 1. 背景与目标

`Module::Leg`（`mod_leg.h` / `mod_leg.cpp`）现在用 `Algorithm::Interpolator` 按"总步数"把整条轨迹预先切好，每拍取一点，速度前馈由相邻两点差分再除以固定的 1 ms 得到。该方案对回调时序敏感。（旧版本）

目标：用一个**状态递推**的目标跟踪器替换前/后组的两个 `Interpolator`。它不依赖步数，不做差分。位置环 PID 与组内交叉耦合保持不变。

### 已与用户确认的设计决策

| 项 | 决定 |
|---|---|
| 加速度限幅位置 | **EMA → 加速度限幅**：目标先过 EMA 得到平滑目标，再由一个受加速度、速度约束的状态机去追它 |
| 速度上限 | **保留**，沿用 `average_speed_` 作为速度上限 |
| 速度前馈 | **给**，直接取跟踪器的速度状态，**不差分** |
| 交叉耦合 | 不变，补偿量仍叠加在速度前馈通道上 |

### 用户未明确、本文档按默认处理的项

| 项 | 默认 |
|---|---|
| 公开接口 | 保持不变；`Init` 的 `interpolator_type` 参数保留签名但不再使用 |
| 完成标志 | `IsFrontMasterAxisDone()` / `IsRearMasterAxisDone()` 改为由跟踪器判定 |
| 换目标 | 运动中可随时换目标，从当前状态继续，不再挂起 |

---

## 2. 算法规格

每组（前、后）各持有一个独立的跟踪器，高度单位 m，向上为正。

状态：平滑目标 $r_s$、参考位置 $p$、参考速度 $v$、最近一次目标 $r$。

参数：时间常数 $\tau$、速度上限 $v_{max}$、加速度上限 $a_{max}$。固定常数：跟随增益 $K=20\ \mathrm{s^{-1}}$。

**每拍按下列顺序执行，顺序不可调换：**

1. 记录 $r\leftarrow$ 本拍目标。
2. EMA：

$$
\alpha=\frac{\Delta t}{\tau+\Delta t},\qquad r_s\leftarrow r_s+\alpha\,(r-r_s)
$$

3. 跟随误差 $e=r_s-p$。
4. 期望速度（取三者最小值，方向取 $e$ 的符号）：

$$
v_{des}=\operatorname{sgn}(e)\,\min\!\left(v_{max},\;K|e|,\;\sqrt{2\,a_{max}\,|e|}\right)
$$

5. 速度限变化率：

$$
v\leftarrow v+\operatorname{clamp}\!\left(v_{des}-v,\;-a_{max}\Delta t,\;a_{max}\Delta t\right)
$$

6. 位置积分：$p\leftarrow p+v\,\Delta t$。
7. 到位吸附：若 $|r-r_s|<\varepsilon_p$ 且 $|r-p|<\varepsilon_p$ 且 $|v|<\varepsilon_v$，则令 $r_s=p=r$、$v=0$。

固定常数（写在 `alg_target_tracker.cpp` 的匿名命名空间，不暴露为参数）：

| 常量 | 值 | 含义 |
|---|---|---|
| `kFollowGain` | 20.0F | 跟随增益 $K$，要求 $K\Delta t<1$ |
| `kSettlePositionEps` | 2e-4F | $\varepsilon_p$，0.2 mm |
| `kSettleSpeedEps` | 2e-3F | $\varepsilon_v$，2 mm/s |

输出给 `Leg` 的量：位置 = $p$，速度前馈 = $v$（状态量，**严禁**用 $p$ 的相邻差分代替）。

### 设计性质（供理解，不需要实现）

- $K|e|$ 项使终点附近为线性段，避免 $\sqrt{\cdot}$ 在 0 点附近离散抖动。
- 大行程时，速度上限与加速度上限起主导作用，EMA 的影响主要体现在小行程与起步段。这是预期行为，不是缺陷。
- 第 7 步的吸附最大只造成 0.2 mm 的位置跳变，位置环可忽略。

---

## 3. 任务一：新增跟踪器类

### 3.1 文件位置

1. 在 `User/Algorithm/` 新增 `alg_target_tracker.h` 与 `alg_target_tracker.cpp`，文件头注释格式与 `mod_leg.h` 一致（`@file @author @date @brief`），`@date` 填 2026-11-30。
2. **先找到 `alg_interpolator.cpp` 是如何加入构建的**（CMakeLists.txt、Keil/IAR 工程文件、Makefile 等），用完全相同的方式加入新的 `.cpp`。找不到或有多种方式时，停下来问用户。
3. 新文件**只允许** `#include <algorithm>`、`<cmath>`，以及自身头文件。不得包含任何 HAL、工程配置或其他项目头文件，这样才能在主机上单独编译做数值验证（见第 6 节）。

### 3.2 接口（头文件必须与此一致）

```cpp
namespace Algorithm
{

class TargetTracker
{
public:
    // 单位与调用方一致 (腿控中为 m, m/s, m/s^2); 三项均须 > 0
    struct Params
    {
        float tau;               // EMA 时间常数 (s)
        float max_speed;         // 速度上限
        float max_acceleration;  // 加速度上限
    };

    // 平滑目标与参考位置都设为 position, 速度清零, 最近目标设为 position
    void Reset(float position);

    // 每个控制周期调用一次; dt 单位 s
    void Update(float target, const Params& params, float dt);

    float GetPosition() const { return position_; }
    float GetSpeed() const { return speed_; }

    // 已吸附到最近一次 Update 的目标
    bool IsFinished() const;

private:
    float smoothed_target_ = 0.0f;
    float position_ = 0.0f;
    float speed_ = 0.0f;
    float target_ = 0.0f;
};

} // namespace Algorithm
```

### 3.3 实现要求

1. `Update` 严格按第 2 节的 7 步顺序实现。
2. 第 7 步的判据写成一个私有辅助判断（或匿名命名空间内的函数），`Update` 的吸附与 `IsFinished()` 共用同一判据，避免两处不一致。若新增私有成员函数，需同步在头文件声明。
3. `Reset` 之后、第一次 `Update` 之前，`IsFinished()` 必须返回 `true`。
4. `std::copysign`、`std::min` 的初始化列表形式、`std::clamp` 可直接使用（C++17）。
5. 不对 `params` 做任何校验，校验由调用方 `Leg::ParamValidation` 负责。

---

## 4. 任务二：改造 `Module::Leg`

逐项修改，每一项独立可核对。

### 4.1 `mod_leg.h`

1. **保留** `#include "alg_interpolator.h"`（`Init` 签名仍引用 `Algorithm::Interpolator::Type`），并**新增** `#include "alg_target_tracker.h"`。
2. 删除公开方法 `SetInterpolatorType`。
3. 四个目标设置函数 `SetTargetFront`、`SetTargetRear`、`SetTarget(float, float)`、`SetTarget(const Height&)`：各自删除 `new_target_flag_ = true;`，其余不变。
4. 新增两个公开设置函数，放在 `SetAverageSpeed` 附近：
   - `void SetEmaTimeConstant(float tau) { ema_tau_ = tau; }`
   - `void SetMaxAcceleration(float acceleration) { max_acceleration_ = acceleration; }`
5. 受保护成员：
   - 删除 `front_master_axis_`、`rear_master_axis_`、`interpolator_type_`，以及它们的注释。
   - 新增 `Algorithm::TargetTracker front_tracker_;`、`Algorithm::TargetTracker rear_tracker_;`，注释写"前/后组目标跟踪器"。
   - 在 `average_speed_` 附近新增 `float ema_tau_ = 0.15f;` 与 `float max_acceleration_ = 0.5f;`，注释写明单位（s、m/s²）。
   - `average_speed_` 的注释改为"点到点速度上限 (m/s)"，**不要改名**。
   - 将 `Height target_, prev_target_;` 改为 `Height target_;`，注释同步更新为只描述当前目标。
   - 删除 `new_target_flag_` 及其上方的 `// debug: ...` 注释。
   - 删除方法声明 `void NewTargetHandler();`。
6. `Init` 的两处声明（`Leg::Init` 与 `LegInteract::Init`）：参数列表与默认值保持不变，只在 `interpolator_type` 这一项旁加注释 `// 已废弃, 不再使用`。

### 4.2 `mod_leg.cpp`

1. **匿名命名空间**：新增常量 `kMinEmaTau = 0.005F`（s）与 `kMinMaxAcceleration = 0.05F`（m/s²），风格和注释参照 `kMinAverageSpeed`。
2. **`Leg::Init`**：
   - 把形参 `interpolator_type` 标记为 `[[maybe_unused]]`。
   - 删除 `interpolator_type_ = interpolator_type;`。
   - `LegInteract::Init` 的定义同样给该形参加 `[[maybe_unused]]`，其内部仍把它原样传给 `Leg::Init`。
3. **`Leg::RunningStep`**：删除 `NewTargetHandler();` 调用，顺序变为 `UpdateData(); CalculateOutput(); LimitOutput(); OutputToMotor();`。
4. **`Leg::ResetMotion`**：函数体改为：
   - `target_ = {};`
   - `front_tracker_.Reset(0.0f);`
   - `rear_tracker_.Reset(0.0f);`
   - `output_ = {};`
   - 原来的 `prev_target_` 哨兵、`new_target_flag_`、两个 `Reset(0.0f, 0.0f, 1, ...)` 全部删除。同步更新该函数上方的注释。
5. **`Leg::EnterRunning`**：保持现有顺序 `ResetMotion(); UpdateData();`，在 `UpdateData()` **之后**、`status_ = Status::kRunning;` **之前**新增：
   - `front_tracker_.Reset(now_height_.front);`
   - `rear_tracker_.Reset(now_height_.rear);`

   这样跟踪器从实测高度（校准位置，约 `initial_height_`）起步，目标 0 会把腿平滑抬离限位。不要改动该函数内 offset 平移的代码。
6. **删除** `Leg::NewTargetHandler()` 的整个定义。
7. **`Leg::CalculateOutput`**：把开头"两组虚拟主轴各自更新 … rear_speed"这一整段（`front_master_axis_.Update()` 到 `rear_speed` 的计算）替换为：
   - 在函数内构造局部 `Algorithm::TargetTracker::Params params = {ema_tau_, average_speed_, max_acceleration_};`
   - `front_tracker_.Update(target_.front, params, kControlPeriod);`
   - `rear_tracker_.Update(target_.rear, params, kControlPeriod);`
   - `front_pos`、`front_speed` 取自 `front_tracker_.GetPosition()` / `GetSpeed()`；`rear_pos`、`rear_speed` 同理取自 `rear_tracker_`。
   - 该函数后面"高度 → 电机转角""交叉耦合补偿"两段**一字不改**。
8. **`Leg::ParamValidation`**：紧接现有 `average_speed_` 校验之后，对 `ema_tau_` 与 `max_acceleration_` 做同样模式的处理：取绝对值；若非有限或小于对应下限，则设为下限。
9. **`Leg::IsFrontMasterAxisDone` / `IsRearMasterAxisDone`**：分别返回 `front_tracker_.IsFinished()` / `rear_tracker_.IsFinished()`。`IsMasterAxisDone` 不变。

### 4.3 不要改动

- `Algorithm::CrossCouple`、`LimitOutput`、`OutputToMotor`、`UpdateData`。
- 找限位流程（`EnterCalibrate`、`HomingStep`）与 `offset_` 的平移逻辑。
- `LegInteract` 的 USB 相关代码。
- `User/Module/Leg/regular_test/` 目录。
- `Algorithm::Interpolator` 本身（其他模块可能还在用）。

---

## 5. 任务三：清理检查与 README

### 5.1 引用清查

在整个仓库搜索下列符号，逐个确认：

`front_master_axis_`、`rear_master_axis_`、`interpolator_type_`、`SetInterpolatorType`、`new_target_flag_`、`prev_target_`、`NewTargetHandler`

- 在 `mod_leg.h` / `mod_leg.cpp` 内应全部消失。
- 在这两个文件**以外**若仍有引用，**停下来向用户汇报，不要自行改**。

### 5.2 更新 `User/Module/Leg/README.md`

只改与本次相关的位置，其余不动：

1. 第 2 节的算法组件表与 `Module::Leg` 成员清单：把 `Interpolator` / 虚拟主轴相关项换成 `Algorithm::TargetTracker`（`front_tracker_` / `rear_tracker_`），并补充 `ema_tau_`、`max_acceleration_`。
2. 第 3 节的 1ms 流程与数据流图：删去 `NewTargetHandler`，规划环节改为"目标跟踪器（EMA → 加速度限幅）"。
3. 第 4.5 节整节重写为第 2 节的算法描述；第 4.6 节中速度前馈的来源改为跟踪器的速度状态，不再是相邻两拍差分。
4. 第 5.2 节 `Init` 示例中注明 `interpolator_type` 已废弃；第 5.3 节补充 `SetEmaTimeConstant` 与 `SetMaxAcceleration` 的用法。

---

## 6. 验收

### 6.1 主机端数值验证（必须完成）

在仓库之外（例如 `/tmp`）写一个临时测试程序，只编译 `alg_target_tracker.cpp`：

```
g++ -std=c++17 -O2 -I <alg 目录> test.cpp alg_target_tracker.cpp -o test
```

测试参数：$\Delta t=0.001$ s，$\tau=0.15$ s，$v_{max}=0.05$ m/s，$a_{max}=0.5$ m/s²。每个用例逐拍检查，全部通过才算验收。浮点比较使用相对容差 $10^{-4}$。

| 用例 | 过程 | 必须满足 |
|---|---|---|
| T1 大阶跃 | `Reset(0)`，目标恒为 0.10，直到 `IsFinished()` 为真或超过 5 s | ① 每拍 $\lvert\Delta v\rvert\le a_{max}\Delta t$；② $\lvert v\rvert\le v_{max}$；③ 位置不超过 0.10 + 1e-6；④ 第一拍 $\lvert v\rvert\le a_{max}\Delta t$；⑤ 完成时刻约 2.2 s（允许 1.8～2.8 s）；⑥ 完成后 `GetSpeed()==0` 且 `GetPosition()==0.10` |
| T2 小阶跃 | `Reset(0)`，目标 0.005 | 同 T1 的 ①②③④⑥，且 `IsFinished()` 在 5 s 内为真 |
| T3 中途反向 | `Reset(0)`，目标 0.10，运行到 1.0 s 后目标改为 0.0，运行到完成 | ① 全程每拍 $\lvert\Delta v\rvert\le a_{max}\Delta t$；② 全程每拍 $\lvert\Delta p\rvert\le v_{max}\Delta t$；③ 位置不低于 −1e-6；④ 最终完成 |
| T4 起点在限位 | `Reset(-0.01)`，目标 0 | 第一拍 $\lvert v\rvert\le a_{max}\Delta t$；位置单调不减；不超过 0；最终完成 |
| T5 已到位 | `Reset(0.05)`，目标 0.05 | 第一次 `Update` 前后 `IsFinished()` 均为真，位置保持 0.05，速度保持 0 |

任何用例失败时，**先检查是否违反了第 2 节的步骤顺序**，再检查实现；不要通过放宽容差让用例通过。

### 6.2 静态与构建检查

1. 第 5.1 节的搜索结果符合要求。
2. 若环境能调用工程构建命令，执行完整构建，零新增警告、零错误。若无法构建（缺交叉工具链等），在汇报中明确写"未构建"，并附上人工逐行核对过的改动清单。
3. 检查 `mod_leg.h` 与 `mod_leg.cpp` 中不再有对已删符号的引用，没有悬空的注释。

### 6.3 上机验证（Agent 不执行，仅写入汇报）

以下由用户上机完成，汇报里列为待办：

1. 单独运行：阶跃目标下无速度冲击，位置到位。
2. 共用回调运行：对比改动前后是否仍出现抖动与停位偏差。
3. 初始参数 $\tau=0.15$ s、$a_{max}=0.5$ m/s²、$K=20$ s⁻¹、$\varepsilon_p=0.2$ mm 均为**未经实测的初值**，需按机构调整。

---

## 7. 交付物与汇报

交付物：

- 新增 `alg_target_tracker.h` / `.cpp`，并已加入构建。
- 修改 `mod_leg.h`、`mod_leg.cpp`、`README.md`。
- 临时测试程序**不入库**。

汇报内容（简明，按此顺序）：

1. 改动文件与每个文件的一句话说明。
2. 第 6.1 节 T1～T5 的结果（通过/失败，T1 的实际完成时刻）。
3. 构建结果，或"未构建"及原因。
4. 第 5.1 节清查中发现的任何文件外引用。
5. 改动期间发现但**未改动**的无关问题（只列出，不处理）。已知两处：`RunningStep` 中掉线检测被注释掉，与 README 的描述不一致；`HomingStep` 循环内修改 `homing_.speed`。
6. 一个待用户决定的遗留项：`Init` 签名里已废弃的 `interpolator_type` 参数及其对 `alg_interpolator.h` 的依赖，是否在调用方确认后彻底移除。
