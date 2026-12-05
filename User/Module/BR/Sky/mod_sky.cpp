/**
* @file mod_sky.cpp
* @author lyh
* @date 2026-10-26
* @brief BR 夹取天空方块: 二连杆臂 + 腕部差动 pitch/yaw
*
* 不做速度规划, 关节目标直接换算成电机位置目标交给位置环;
* 位置环的输出(即速度目标)用 SetOutMax 限幅。
*/
#include "mod_sky.h"
#include "drv_math.h"

#include <cmath>

namespace
{

// 位置环输出(速度目标)的最小限幅, 防止参数为 0 或非有限值时 SetOutMax 收到非法值
constexpr float kMinOutMax = 0.1F;

// 运行阶段: 位置环 + 速度环
constexpr Device::MotorDjiC620::Parameters kRunningParamsC620 = {
    .pid_position = {
        .k_p = 10.0F, .k_i = 0.0F, .k_d = 0.0F
    },
    .pid_omega = {
        .k_p = 2.0F, .k_i = 0.0F, .k_d = 0.0F, .out_max = 0.0F
    },
};

constexpr Device::MotorDjiC610::Parameters kRunningParamsC610 = {
    .pid_position = {
        .k_p = 20.0F, .k_i = 0.0F, .k_d = 0.0F
    },
    .pid_omega = {
        .k_p = 6.0F, .k_i = 0.0F, .k_d = 0.0F, .out_max = 0.0F
    },
};

// 找零阶段: 只用速度环
constexpr Device::MotorDjiC620::Parameters kHomingParamsC620 = {
    .pid_position = {
        .k_p = 0.0F, .k_i = 0.0F, .k_d = 0.0F
    },
    .pid_omega = {
        .k_p = 2.4F, .k_i = 0.0F, .k_d = 0.0F, .out_max = 10.0F
    },
};

constexpr Device::MotorDjiC610::Parameters kHomingParamsC610 = {
    .pid_position = {
        .k_p = 0.0F, .k_i = 0.0F, .k_d = 6.0F
    },
    .pid_omega = {
        .k_p = 1.5F, .k_i = 0.0F, .k_d = 0.0F, .out_max = 6.0F
    },
};

} // namespace

namespace Module
{

Sky::Sky(const MotorGroup& motor_group, const Mechanical& mechanical)
    : motor_group_(motor_group), mechanical_(mechanical)
{
}

void Sky::Init()
{
    Init(Homing{});
}

/**
 * @brief 初始化, 只准备状态, 不碰电机
 *
 * 电机等进入 kCalibrate 后再切换成速度环; 上电期间不输出任何控制量。
 */
void Sky::Init(const Homing& homing)
{
    homing_ = homing;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        homing_done_[i] = false;
        offset_[i] = 0.0F;
        gravity_current_[i] = 0.0F;
        target_motor_angle_[i] = 0.0F;
    }

    target_ = {};
    now_ = {};
    status_ = Status::kInit;
}

void Sky::TimCalculatePeriodElapsedCallback()
{
    ParamValidation();
    FiniteStateMachine();

    // kInit 阶段不驱动电机, 也不发送任何控制量
    if (status_ == Status::kInit) return;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        CalculateMotor(i);
    }
}

// 按当前状态分发, 每拍只执行本状态的动作
void Sky::FiniteStateMachine()
{
    switch (status_)
    {
    case Status::kInit:
        if (GetMotorAllEnabled())
        {
            EnterCalibrate();
        }
        break;

    case Status::kCalibrate:
        if (HomingStep())
        {
            EnterRunning();
        }
        break;

    case Status::kRunning:
        RunningStep();
        break;

    case Status::kError:
        ErrorStep();
        break;
    }
}

// 进入找零: 三台都切速度环, elbow 与腕部整组并行找限位
void Sky::EnterCalibrate()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        homing_done_[i] = false;
        InitMotor(i, Device::MotorControlMethod::kSpeed, false);
    }

    status_ = Status::kCalibrate;
}

/**
 * @brief 找零一步
 *
 * elbow 独立顶自己的硬限位;
 * 腕部两台必须同向驱动、按 pitch 一个自由度处理, 任一堵转就两台同时停,
 * 否则单动一台腕电机只会产生纯 yaw, 而 yaw 没有限位, 会一直转。
 */
bool Sky::HomingStep()
{
    if (!GetMotorAllEnabled())
    {
        EnterError();
        return false;
    }

    // ---- elbow: 独立找限位 ----
    if (homing_done_[0])
    {
        SetFeedforwardOmega(0, 0.0F);
        SetFeedforwardCurrent(0, 0.0F);
        SetTargetPosition(0, offset_[0]);
    }
    else
    {
        Device::CalibrateParams params = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            // 关节角速度换算成电机输出轴角速度, 符号由带符号减速比决定
            .motion_value = mechanical_.elbow * homing_.elbow_speed,
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            .detect_threshold = std::abs(mechanical_.elbow * homing_.elbow_speed_threshold),
            .debounce_us = homing_.debounce_ms * 1000U,
        };

        float offset = 0.0F;
        if (CalibrateMotor(0, params, offset))
        {
            offset_[0] = offset;
            homing_done_[0] = true;

            // 立即退出速度模式, 在等腕部时保持当前位置
            InitMotor(0, Device::MotorControlMethod::kPosition, true);
            SetTargetPosition(0, offset_[0]);
        }
    }

    // ---- 腕部: 整组按 pitch 找限位 ----
    if (homing_done_[1] && homing_done_[2])
    {
        for (uint32_t i = 1; i < kMotorNum; i++)
        {
            SetFeedforwardOmega(i, 0.0F);
            SetFeedforwardCurrent(i, 0.0F);
            SetTargetPosition(i, offset_[i]);
        }
    }
    else
    {
        // 只改 pitch, 不改 yaw: 两台的关节角速度都是 pitch_speed / 2
        Device::CalibrateParams params_l = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            .motion_value = mechanical_.wrist_l * homing_.pitch_speed * 0.5F,
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            .detect_threshold =
                std::abs(mechanical_.wrist_l * homing_.pitch_speed_threshold * 0.5F),
            .debounce_us = homing_.debounce_ms * 1000U,
        };
        Device::CalibrateParams params_r = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            .motion_value = mechanical_.wrist_r * homing_.pitch_speed * 0.5F,
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            .detect_threshold =
                std::abs(mechanical_.wrist_r * homing_.pitch_speed_threshold * 0.5F),
            .debounce_us = homing_.debounce_ms * 1000U,
        };

        float offset_l = 0.0F;
        float offset_r = 0.0F;
        const bool done_l = CalibrateMotor(1, params_l, offset_l);
        const bool done_r = CalibrateMotor(2, params_r, offset_r);

        if (done_l || done_r)
        {
            // pitch 已到硬限位, 整个腕部输出不能再动, 两台当前姿态即下限位姿态;
            // 任一台先判定堵转就两台一起停, 绝不让另一台继续单独转。
            offset_[1] = done_l ? offset_l : GetNowAngle(1);
            offset_[2] = done_r ? offset_r : GetNowAngle(2);
            homing_done_[1] = true;
            homing_done_[2] = true;

            for (uint32_t i = 1; i < kMotorNum; i++)
            {
                InitMotor(i, Device::MotorControlMethod::kPosition, true);
                SetTargetPosition(i, offset_[i]);
            }
        }
    }

    return homing_done_[0] && homing_done_[1] && homing_done_[2];
}

/**
 * @brief 进入运行: 把限位姿态平移到 initial_angle_ 定义的零点
 *
 * 与 Leg 的 initial_height_ 相同: 平移 offset_, 而不是改限位读数。
 */
void Sky::EnterRunning()
{
    // 限位姿态对应的关节值: q_i 平移到 initial_angle_
    offset_[0] -= initial_angle_.elbow_global * mechanical_.elbow;

    // yaw 的零点就定义在找零姿态, 不平移
    const float pitch_local_init =
        initial_angle_.pitch_global - initial_angle_.elbow_global;
    const float q_l_init = 0.5F * pitch_local_init;
    const float q_r_init = 0.5F * pitch_local_init;
    offset_[1] -= q_l_init * mechanical_.wrist_l;
    offset_[2] -= q_r_init * mechanical_.wrist_r;

    // 刷新 now_, 令 target_ 从当前姿态起步, 避免一进运行就回零
    UpdateData();
    target_ = now_;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        InitMotor(i, Device::MotorControlMethod::kPosition, true);
        SetTargetPosition(i, GetNowAngle(i));
    }

    status_ = Status::kRunning;
}

// 进入故障状态: 以当前位置保持, 前馈只留重力
void Sky::EnterError()
{
    if (status_ == Status::kError) return;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        InitMotor(i, Device::MotorControlMethod::kPosition, true);
        SetTargetPosition(i, GetNowAngle(i));
        SetFeedforwardOmega(i, 0.0F);
        SetFeedforwardCurrent(i, 0.0F);
    }

    status_ = Status::kError;
}

// 正常运行: 更新反馈 -> 重力前馈 -> 逆解 -> 限幅 -> 输出
void Sky::RunningStep()
{
    UpdateData();
    CalculateGravityComp();
    CalculateOutput();
    LimitOutput();
    OutputToMotor();
}

// 故障锁存: 保持位置, 只清速度前馈
void Sky::ErrorStep()
{
    UpdateData();
    CalculateGravityComp();

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        SetFeedforwardOmega(i, 0.0F);
        SetFeedforwardCurrent(i, gravity_current_[i]);
    }
}

/**
 * @brief 正解: 电机角 -> 关节
 *
 *   q_i         = (θ_i - offset_i) / R_i     // 各电机对应的关节角
 *   elbow       = q_e
 *   pitch_local = q_l + q_r                 // 腕部关节角(连杆夹角)
 *   pitch       = elbow + pitch_local       // 前臂绝对角
 *   yaw         = q_l - q_r                 // 相对角
 */
void Sky::MotorToJoint(const float* motor_angle, Joint& joint) const
{
    const float q_e = (motor_angle[0] - offset_[0]) / mechanical_.elbow;
    const float q_l = (motor_angle[1] - offset_[1]) / mechanical_.wrist_l;
    const float q_r = (motor_angle[2] - offset_[2]) / mechanical_.wrist_r;

    const float pitch_local = q_l + q_r;

    joint.elbow_global = q_e;
    joint.pitch_global = q_e + pitch_local;
    joint.yaw_relative = q_l - q_r;
}

/**
 * @brief 逆解: 关节 -> 电机角
 *
 *   pitch_local = pitch - elbow
 *   q_e = elbow
 *   q_l = (pitch_local + yaw) / 2
 *   q_r = (pitch_local - yaw) / 2
 *   θ_i = offset_i + R_i * q_i
 *
 * 肘部目标一变, pitch_local 自动变号补偿, 保证 pitch_global 是绝对角。
 */
void Sky::JointToMotor(const Joint& joint, float* motor_angle) const
{
    const float pitch_local = joint.pitch_global - joint.elbow_global;

    const float q_e = joint.elbow_global;
    const float q_l = 0.5F * (pitch_local + joint.yaw_relative);
    const float q_r = 0.5F * (pitch_local - joint.yaw_relative);

    motor_angle[0] = offset_[0] + mechanical_.elbow * q_e;
    motor_angle[1] = offset_[1] + mechanical_.wrist_l * q_l;
    motor_angle[2] = offset_[2] + mechanical_.wrist_r * q_r;
}

void Sky::UpdateData()
{
    float motor_angle[kMotorNum] = {};

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_angle[i] = GetNowAngle(i);
    }

    MotorToJoint(motor_angle, now_);
}

/**
 * @brief 重力前馈电流
 *
 * 角度约定: 0 = 水平, 向上为正, 所以重力矩正比于 cos(绝对角)。
 * elbow 由自己承担; pitch 的重力矩对半分给两台腕电机。
 * 乘 sign(R) 是因为关节力矩到电机电流的方向由装配方向决定;
 * kff 直接按电机侧电流整定, 不除 ratio。
 */
void Sky::CalculateGravityComp()
{
    const float sign_elbow = mechanical_.elbow < 0.0F ? -1.0F : 1.0F;
    const float sign_wrist_l = mechanical_.wrist_l < 0.0F ? -1.0F : 1.0F;
    const float sign_wrist_r = mechanical_.wrist_r < 0.0F ? -1.0F : 1.0F;

    gravity_current_[0] = gravity_kff_[0] * std::cos(now_.elbow_global) * sign_elbow;

    const float pitch_current = gravity_kff_[1] * std::cos(now_.pitch_global);
    gravity_current_[1] = 0.5F * pitch_current * sign_wrist_l;
    gravity_current_[2] = 0.5F * pitch_current * sign_wrist_r;
}

void Sky::CalculateOutput()
{
    JointToMotor(target_, target_motor_angle_);
}

/**
 * @brief 限速: 只限位置环的输出(即速度目标), 速度环本身不限
 *
 * 位置环输出单位是电机输出轴 rad/s。
 * 单台腕电机最坏情况下同时承担 pitch 和 yaw 的一半, 所以上限取两者之和的一半。
 */
void Sky::LimitOutput()
{
    const float speed_elbow = std::abs(speed_max_.elbow_global);
    const float speed_pitch = std::abs(speed_max_.pitch_global);
    const float speed_yaw = std::abs(speed_max_.yaw_relative);
    const float speed_wrist_joint = 0.5F * (speed_pitch + speed_yaw);

    float out_max_elbow = speed_elbow * std::abs(mechanical_.elbow);
    float out_max_l = speed_wrist_joint * std::abs(mechanical_.wrist_l);
    float out_max_r = speed_wrist_joint * std::abs(mechanical_.wrist_r);

    if (!std::isfinite(out_max_elbow) || out_max_elbow < kMinOutMax) out_max_elbow = kMinOutMax;
    if (!std::isfinite(out_max_l) || out_max_l < kMinOutMax) out_max_l = kMinOutMax;
    if (!std::isfinite(out_max_r) || out_max_r < kMinOutMax) out_max_r = kMinOutMax;

    SetPositionOutMax(0, out_max_elbow);
    SetPositionOutMax(1, out_max_l);
    SetPositionOutMax(2, out_max_r);
}

void Sky::OutputToMotor()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // C610 每拍都会清空前馈, 所以每拍都要重设
        SetFeedforwardOmega(i, 0.0F);
        SetFeedforwardCurrent(i, gravity_current_[i]);
        SetTargetPosition(i, target_motor_angle_[i]);
    }
}

/**
 * @brief 参数合法化, 每拍第一件事
 *
 * 机械参数非法时锁存故障; 目标先挡掉非有限值, 再按关节限位夹紧。
 *
 * 腕部限位作用在每台腕电机自己的关节角 q_l / q_r 上, 而不是合成后的
 * pitch_local: 合成角在范围内时, 单个关节仍可能超限(尤其 yaw != 0),
 * 而 (pitch, yaw) 平面上的可行域是两个关节各自范围构成的平行四边形。
 */
void Sky::ParamValidation()
{
    // 减速比为 0 会除零, 非有限值会污染整条链路
    if (!std::isfinite(mechanical_.elbow) || mechanical_.elbow == 0.0F ||
        !std::isfinite(mechanical_.wrist_l) || mechanical_.wrist_l == 0.0F ||
        !std::isfinite(mechanical_.wrist_r) || mechanical_.wrist_r == 0.0F)
    {
        EnterError();
        return;
    }

    // 找零参数非法时锁存故障; 阈值必须小于找零速度, 否则正常转动也会被判成堵转
    const float elbow_speed = std::abs(homing_.elbow_speed);
    const float pitch_speed = std::abs(homing_.pitch_speed);
    if (!std::isfinite(homing_.elbow_speed) || elbow_speed <= 0.0F ||
        !std::isfinite(homing_.elbow_speed_threshold) ||
        homing_.elbow_speed_threshold <= 0.0F ||
        homing_.elbow_speed_threshold >= elbow_speed ||
        !std::isfinite(homing_.pitch_speed) || pitch_speed <= 0.0F ||
        !std::isfinite(homing_.pitch_speed_threshold) ||
        homing_.pitch_speed_threshold <= 0.0F ||
        homing_.pitch_speed_threshold >= pitch_speed)
    {
        EnterError();
        return;
    }

    // 限位本身必须有序
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        if (!std::isfinite(limit_[i].min) || !std::isfinite(limit_[i].max) ||
            limit_[i].min > limit_[i].max)
        {
            EnterError();
            return;
        }
    }
    if (!std::isfinite(yaw_limit_.min) || !std::isfinite(yaw_limit_.max) ||
        yaw_limit_.min > yaw_limit_.max)
    {
        EnterError();
        return;
    }

    if (!std::isfinite(target_.elbow_global)) target_.elbow_global = 0.0F;
    if (!std::isfinite(target_.pitch_global)) target_.pitch_global = 0.0F;
    if (!std::isfinite(target_.yaw_relative)) target_.yaw_relative = 0.0F;

    using namespace Driver;

    // elbow 自己的关节角
    MathConstrain(&target_.elbow_global, limit_[0].min, limit_[0].max);

    // yaw 的线缆限位先夹, 再拆成两个腕关节
    MathConstrain(&target_.yaw_relative, yaw_limit_.min, yaw_limit_.max);

    // 逆解到两个腕关节自身的角度
    const float pitch_local = target_.pitch_global - target_.elbow_global;
    float q_l = 0.5F * (pitch_local + target_.yaw_relative);
    float q_r = 0.5F * (pitch_local - target_.yaw_relative);

    // 各关节按自己的限位独立夹紧
    MathConstrain(&q_l, limit_[1].min, limit_[1].max);
    MathConstrain(&q_r, limit_[2].min, limit_[2].max);

    // 回写可达的目标: JointToMotor 逆解出来就是这两个 q
    target_.pitch_global = target_.elbow_global + q_l + q_r;
    target_.yaw_relative = q_l - q_r;
}

bool Sky::IsHomingDone() const
{
    return homing_done_[0] && homing_done_[1] && homing_done_[2];
}

bool Sky::GetMotorAllEnabled() const
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        if (!IsMotorEnabled(i))
        {
            return false;
        }
    }

    return true;
}

void Sky::SetLimit(uint32_t index, float min, float max)
{
    if (index >= kMotorNum) return;

    limit_[index].min = min;
    limit_[index].max = max;
}

const Sky::Limit& Sky::GetLimit(uint32_t index) const
{
    // 越界时返回第 0 项, 这里只用于调试读取, 不做错误处理
    return limit_[index < kMotorNum ? index : 0];
}

void Sky::SetYawLimit(float min, float max)
{
    yaw_limit_.min = min;
    yaw_limit_.max = max;
}

void Sky::SetGravityKff(uint32_t index, float kff)
{
    if (index >= kMotorNum - 1) return;

    gravity_kff_[index] = kff;
}

float Sky::GetGravityKff(uint32_t index) const
{
    if (index >= kMotorNum - 1) return 0.0F;

    return gravity_kff_[index];
}

void Sky::Tim100msAlivePeriodElapsedCallback()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        MotorAlive100ms(i);
    }
}

//
// 三台电机类型不同, 下面这些函数把差异收在一处
//

void Sky::InitMotor(uint32_t index, Device::MotorControlMethod method, bool running)
{
    switch (index)
    {
    case 0:
        motor_group_.motor_elbow->Init(method,
            running ? kRunningParamsC620 : kHomingParamsC620);
        break;
    case 1:
        motor_group_.motor_wrist_l->Init(method,
            running ? kRunningParamsC610 : kHomingParamsC610);
        break;
    case 2:
        motor_group_.motor_wrist_r->Init(method,
            running ? kRunningParamsC610 : kHomingParamsC610);
        break;
    default:
        break;
    }
}

void Sky::CalculateMotor(uint32_t index)
{
    switch (index)
    {
    case 0: motor_group_.motor_elbow->Calculate(); break;
    case 1: motor_group_.motor_wrist_l->Calculate(); break;
    case 2: motor_group_.motor_wrist_r->Calculate(); break;
    default: break;
    }
}

void Sky::SetTargetPosition(uint32_t index, float position)
{
    switch (index)
    {
    case 0: motor_group_.motor_elbow->SetTargetPosition(position); break;
    case 1: motor_group_.motor_wrist_l->SetTargetPosition(position); break;
    case 2: motor_group_.motor_wrist_r->SetTargetPosition(position); break;
    default: break;
    }
}

void Sky::SetFeedforwardOmega(uint32_t index, float omega)
{
    switch (index)
    {
    case 0: motor_group_.motor_elbow->SetFeedforwardOmega(omega); break;
    case 1: motor_group_.motor_wrist_l->SetFeedforwardOmega(omega); break;
    case 2: motor_group_.motor_wrist_r->SetFeedforwardOmega(omega); break;
    default: break;
    }
}

void Sky::SetFeedforwardCurrent(uint32_t index, float current)
{
    switch (index)
    {
    case 0: motor_group_.motor_elbow->SetFeedforwardCurrent(current); break;
    case 1: motor_group_.motor_wrist_l->SetFeedforwardCurrent(current); break;
    case 2: motor_group_.motor_wrist_r->SetFeedforwardCurrent(current); break;
    default: break;
    }
}

void Sky::SetPositionOutMax(uint32_t index, float out_max)
{
    switch (index)
    {
    case 0: motor_group_.motor_elbow->pid_position.SetOutMax(out_max); break;
    case 1: motor_group_.motor_wrist_l->pid_position.SetOutMax(out_max); break;
    case 2: motor_group_.motor_wrist_r->pid_position.SetOutMax(out_max); break;
    default: break;
    }
}

float Sky::GetNowAngle(uint32_t index) const
{
    switch (index)
    {
    case 0: return motor_group_.motor_elbow->GetNowAngle();
    case 1: return motor_group_.motor_wrist_l->GetNowAngle();
    case 2: return motor_group_.motor_wrist_r->GetNowAngle();
    default: return 0.0F;
    }
}

bool Sky::IsMotorEnabled(uint32_t index) const
{
    switch (index)
    {
    case 0: return motor_group_.motor_elbow->GetStatus() == Device::MotorStatus::kEnable;
    case 1: return motor_group_.motor_wrist_l->GetStatus() == Device::MotorStatus::kEnable;
    case 2: return motor_group_.motor_wrist_r->GetStatus() == Device::MotorStatus::kEnable;
    default: return false;
    }
}

bool Sky::CalibrateMotor(uint32_t index, const Device::CalibrateParams& params,
    float& offset)
{
    switch (index)
    {
    case 0: return motor_group_.motor_elbow->Calibrate(params, offset);
    case 1: return motor_group_.motor_wrist_l->Calibrate(params, offset);
    case 2: return motor_group_.motor_wrist_r->Calibrate(params, offset);
    default: return false;
    }
}

void Sky::MotorAlive100ms(uint32_t index)
{
    switch (index)
    {
    case 0: motor_group_.motor_elbow->Tim100msAlivePeriodElapsedCallback(); break;
    case 1: motor_group_.motor_wrist_l->Tim100msAlivePeriodElapsedCallback(); break;
    case 2: motor_group_.motor_wrist_r->Tim100msAlivePeriodElapsedCallback(); break;
    default: break;
    }
}

} // namespace Module
