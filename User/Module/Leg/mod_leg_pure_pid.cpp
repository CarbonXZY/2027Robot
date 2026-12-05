/**
* @file mod_leg_pure_pid.cpp
* @author lyh
* @date 2026-11-30
* @brief 腿控(纯位置环版本): 4 个齿轮齿条, 前后两组各自同步
*
*/
#include "mod_leg.h"
#include "drv_math.h"

#include <cmath>

#include "Communication_Interface.hpp"
#include "mid_config.h"

namespace
{

// 到位位置判定阈值 (m)
constexpr float kInPositionThreshold = 1e-2F;
// 到位速度判定阈值 (m)
constexpr float kInSpeedThreshold = 1e-2F;

// 最大速度的最小值 (EPSILON)
constexpr float kMaxSpeedMin = 0.01F;

// 重力补偿电流 (A), 下标顺序 lf, rf, lr, rr
constexpr std::array<float, Module::Leg::kMotorNum> kGravityComp = {
    2.5F, -2.5F, -2.5F, 2.5F};

// 找限位阶段: 只用速度环
constexpr Device::MotorDjiC620::Parameters kHomingParams = {
    .pid_omega = {
        .k_p = 2.0F, .k_i = 0.0F, .k_d = 0.0F
    },
};

} // namespace

namespace Module
{

LegPurePid::LegPurePid(const std::array<Device::MotorDjiC620*, kMotorNum>& motors,
    const Mechanical& mechanical)
    : mechanical_(mechanical)
{
    motor_group_.lf = motors[0];
    motor_group_.rf = motors[1];
    motor_group_.lr = motors[2];
    motor_group_.rr = motors[3];
}

LegPurePid::LegPurePid(const MotorGroup& motor_group, const Mechanical& mechanical)
    : motor_group_(motor_group), mechanical_(mechanical)
{
}

/**
 * @brief 初始化
 * @param max_speed 位置环输出对应的最大高度速度 (m/s)
 * @param homing 主动找限位参数
 * @param running_params 各台电机的运行参数, 下标顺序 lf, rf, lr, rr
 * @param cross_couple_kp 交叉耦合刚度, 前后两组相同; 默认 0, 不启用
 *
 */
void LegPurePid::Init(float max_speed, const Homing& homing,
    const std::array<MotorParameters, Leg::kMotorNum>& running_params,
    float cross_couple_kp)
{
    // 速度只接受正数, 非正数统一退回下限
    max_speed_ = max_speed > kMaxSpeedMin ? max_speed : kMaxSpeedMin;
    homing_ = homing;
    running_params_ = running_params;

    // 这里不碰电机, 等进入 kCalibrate 后再切换为速度环参数
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        homing_done_[i] = false;
    }
    ResetMotion();

    // 前后两组各自独立, 刚度分别设置
    cross_couple_front_.SetKp(cross_couple_kp);
    cross_couple_rear_.SetKp(cross_couple_kp);
    cross_couple_front_.Init(kGroupMotorNum);
    cross_couple_rear_.Init(kGroupMotorNum);

    status_ = Status::kInit;
}

void LegPurePid::TimCalculatePeriodElapsedCallback()
{
    ParamValidation();
    FiniteStateMachine();

    // kInit 阶段不驱动电机, 也不发送任何控制量
    if (status_ == Status::kInit) return;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Calculate();
    }
}

// 按当前状态分发, 每拍只执行本状态的动作
void LegPurePid::FiniteStateMachine()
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

// 进入找限位: 只用速度环
void LegPurePid::EnterCalibrate()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        homing_done_[i] = false;
    }
    ResetMotion();

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Init(Device::MotorControlMethod::kSpeed, kHomingParams);
    }

    status_ = Status::kCalibrate;
}

// 找限位: 逐台低速向下, 堵转后记录零点并切回位置环保持
bool LegPurePid::HomingStep()
{
    if (!GetMotorAllEnabled())
    {
        EnterError();
        return false;
    }

    bool all_done = true;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 已完成: 位置保持, 不再参与找限位
        if (homing_done_[i])
        {
            motor_group_[i]->SetFeedforwardOmega(0.0f);
            motor_group_[i]->SetFeedforwardCurrent(0.0f);
            // motor_group_[i]->SetTargetPosition(offset_[i]);
            motor_group_[i]->SetTargetPosition(0.0f);
            continue;
        }

        all_done = false;

        homing_.speed = std::abs(homing_.speed);
        // 高度速度换算成电机角速度, 方向与 direction_sign 一致
        Device::CalibrateParams params = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            .motion_value = -homing_.speed * static_cast<float>(mechanical_.direction_sign[i]) /
                mechanical_.equivalent_radius[i],
            // 速度判据: 实测转速持续低于阈值判定到底
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            // 高度阈值 (m/s) 换算成输出轴角速度 (rad/s)
            .detect_threshold = homing_.speed_threshold / mechanical_.equivalent_radius[i],
            // ms -> us
            .debounce_us = homing_.debounce_ms * 1000U,
        };

        // 找限位期间清掉前馈, 避免影响堵转判据
        motor_group_[i]->SetFeedforwardOmega(0.0f);
        motor_group_[i]->SetFeedforwardCurrent(0.0f);

        // Calibrate 的输出参数, 已不再使用
        float offset = 0.0f;
        if (motor_group_[i]->Calibrate(params, offset))
        {
            // offset_[i] = offset;   // 已改用 ZeroEncoder
            homing_done_[i] = true;

            // 堵转点清零, 之后角度 0 即校准位置
            motor_group_[i]->ZeroEncoder();

            // 立即退出速度模式, 在等待其他腿时保持当前位置
            motor_group_[i]->Init(Device::MotorControlMethod::kPosition, running_params_[i]);
            // motor_group_[i]->SetTargetPosition(offset_[i]);
            motor_group_[i]->SetTargetPosition(0.0f);
        }
    }

    return all_done;
}

// 进入运行: 零点已由下限位确定并平移到 initial_height_, 两组目标都从 0 开始
void LegPurePid::EnterRunning()
{

    // 切回运行时位置环, 同时清掉速度环积分与前馈
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Init(Device::MotorControlMethod::kPosition, running_params_[i]);
    }

    // 校准位置对应高度 initial_height_: 已由换算公式中的 initial_height_ 体现, 不再平移 offset_
    // for (uint32_t i = 0; i < kMotorNum; i++)
    // {
    //     offset_[i] -= initial_height_ * static_cast<float>(mechanical_.direction_sign[i]) /
    //         mechanical_.equivalent_radius[i];
    // }

    // 重置运动状态 (目标 0, 即比校准点高 -initial_height_) 并刷新当前高度
    ResetMotion();
    UpdateData();

    // 进入运行后才加重力补偿电流, 校准阶段保持 0
    gravity_comp = kGravityComp;

    status_ = Status::kRunning;
}

// 正常运行: 更新反馈 -> 直接输出 -> 下发
void LegPurePid::RunningStep()
{
    // if (!GetMotorAllEnabled())
    // {
    //     EnterError();
    //     return;
    // }

    UpdateData();
    CalculateOutput();
    LimitOutput();
    OutputToMotor();
}

// 进入故障状态: 先退出速度模式并以当前位置保持, 再锁存
void LegPurePid::EnterError()
{
    if (status_ == Status::kError) return;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Init(Device::MotorControlMethod::kPosition, running_params_[i]);
        motor_group_[i]->SetTargetPosition(motor_group_[i]->GetNowAngle());
        motor_group_[i]->SetFeedforwardOmega(0.0f);
        motor_group_[i]->SetFeedforwardCurrent(gravity_comp[i]);
    }

    status_ = Status::kError;
}

// 故障锁存: 停止更新目标, 只清速度前馈
void LegPurePid::ErrorStep()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->SetFeedforwardOmega(0.0f);
        motor_group_[i]->SetFeedforwardCurrent(gravity_comp[i]);
    }
}

// 4 台电机是否全部在线
bool LegPurePid::GetMotorAllEnabled() const
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        if (motor_group_[i]->GetStatus() != Device::MotorStatus::kEnable)
        {
            return false;
        }
    }

    return true;
}

// 清空运动状态: 目标清零, 输出清零
void LegPurePid::ResetMotion()
{
    target_ = {};

    output_ = {};
}

void LegPurePid::UpdateData()
{
    // 前/后组的腿高速度累加 (m/s)
    float front_speed_sum = 0.0f;
    float rear_speed_sum = 0.0f;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 电机转角换算成齿条直线高度 (m), 堵转点已由 ZeroEncoder 清零, 校准点对应 initial_height_
        // const float height = (motor_group_[i]->GetNowAngle() - offset_[i]) *
        //     mechanical_.direction_sign[i] * mechanical_.equivalent_radius[i];
        const float height = motor_group_[i]->GetNowAngle() *
            mechanical_.direction_sign[i] * mechanical_.equivalent_radius[i] + initial_height_;

        // 电机输出轴转速换算成高度速度 (m/s)
        const float height_speed = motor_group_[i]->GetNowOmega() *
            static_cast<float>(mechanical_.direction_sign[i]) * mechanical_.equivalent_radius[i];

        leg_height_[i] = height;

        // 前组 0/1, 后组重新编号为 0/1
        if (i < kGroupMotorNum)
        {
            cross_couple_front_.SetNow(height, i);
            front_speed_sum += height_speed;
        }
        else
        {
            cross_couple_rear_.SetNow(height, i - kGroupMotorNum);
            rear_speed_sum += height_speed;
        }
    }

    // 获取各组当前平均高度
    cross_couple_front_.CalculateNowAverage();
    cross_couple_rear_.CalculateNowAverage();
    now_height_.front = cross_couple_front_.GetNowAverage();
    now_height_.rear = cross_couple_rear_.GetNowAverage();

    // 获取各组当前平均速度
    now_speed_.front = front_speed_sum / static_cast<float>(kGroupMotorNum);
    now_speed_.rear = rear_speed_sum / static_cast<float>(kGroupMotorNum);
}

void LegPurePid::CalculateOutput()
{
    // 目标高度直接给到电机位置环, 不经过任何规划
    const float front_pos = target_.front;
    const float rear_pos = target_.rear;

    for (uint32_t i = 0; i < kGroupMotorNum; i++)
    {
        // 高度 -> 电机转角, direction_sign 的逆等于自身
        const float ratio = static_cast<float>(mechanical_.direction_sign[i]) /
            mechanical_.equivalent_radius[i];
        // output_.position_real[i] = front_pos * ratio + offset_[i];
        output_.position_real[i] = (front_pos - initial_height_) * ratio;
        output_.speed_kff[i] = 0.0f;
    }

    for (uint32_t i = kGroupMotorNum; i < kMotorNum; i++)
    {
        const float ratio = static_cast<float>(mechanical_.direction_sign[i]) /
            mechanical_.equivalent_radius[i];
        // output_.position_real[i] = rear_pos * ratio + offset_[i];
        output_.position_real[i] = (rear_pos - initial_height_) * ratio;
        output_.speed_kff[i] = 0.0f;
    }

    // 交叉耦合补偿, 预留; kp = 0 时输出恒为 0
    if (cross_couple_enable_)
    {
        cross_couple_front_.Update();
        cross_couple_rear_.Update();

        for (uint32_t i = 0; i < kGroupMotorNum; i++)
        {
            const float ratio = static_cast<float>(mechanical_.direction_sign[i]) /
                mechanical_.equivalent_radius[i];
            output_.speed_kff[i] += cross_couple_front_.GetOutput()[i] * ratio;
        }

        for (uint32_t i = kGroupMotorNum; i < kMotorNum; i++)
        {
            const float ratio = static_cast<float>(mechanical_.direction_sign[i]) /
                mechanical_.equivalent_radius[i];
            output_.speed_kff[i] +=
                cross_couple_rear_.GetOutput()[i - kGroupMotorNum] * ratio;
        }
    }
}

// 参数合法化
void LegPurePid::ParamValidation()
{
    using namespace Driver;

    // MathConstrain 不处理 NaN, 先挡掉非有限值
    if (!std::isfinite(target_.front)) target_.front = 0.0f;
    if (!std::isfinite(target_.rear)) target_.rear = 0.0f;
    MathConstrain(&target_.front, 0.0f, mechanical_.max_height.front);
    MathConstrain(&target_.rear, 0.0f, mechanical_.max_height.rear);

    max_speed_ = std::abs(max_speed_);
    if (!std::isfinite(max_speed_) || max_speed_ < kMaxSpeedMin)
    {
        max_speed_ = kMaxSpeedMin;
    }

    // 机械参数非法时锁存故障, 避免除零和符号错误
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        if (!std::isfinite(mechanical_.equivalent_radius[i]) ||
            mechanical_.equivalent_radius[i] <= 0.0f ||
            (mechanical_.direction_sign[i] != 1 && mechanical_.direction_sign[i] != -1) ||
            (mechanical_.max_height.front <= 0 || mechanical_.max_height.rear <= 0))
        {
            EnterError();
        }
    }

    // initial_height_ 必须非正: 正值会让进入 kRunning 后的目标 0 位于下限位以下
    if (!std::isfinite(initial_height_) || initial_height_ > 0.0f)
    {
        EnterError();
    }

    // 找限位参数非法时锁存故障; 阈值必须小于下降速度, 否则正常下降也会被判成堵转
    if (!std::isfinite(homing_.speed) || homing_.speed <= 0.0f ||
        !std::isfinite(homing_.speed_threshold) || homing_.speed_threshold <= 0.0f ||
        homing_.speed_threshold >= homing_.speed)
    {
        EnterError();
    }
}

void LegPurePid::OutputToMotor()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 设置重力补偿
        motor_group_[i]->SetFeedforwardCurrent(gravity_comp[i]);

        // 设置速度前馈 (仅交叉耦合补偿, kp = 0 时为 0)
        motor_group_[i]->SetFeedforwardOmega(output_.speed_kff[i]);

        // 设置位置目标
        motor_group_[i]->SetTargetPosition(output_.position_real[i]);
    }
}

// 限制位置环输出: 最大速度对应的输出轴角速度
void LegPurePid::LimitOutput()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 高度速度 -> 输出轴角速度 (rad/s), 上限与方向无关
        const float max_omega = max_speed_ / mechanical_.equivalent_radius[i];

        // 位置环输出即速度目标, 限制在最大速度以内
        motor_group_[i]->pid_position.SetOutMax(max_omega);
    }
}

void LegPurePid::Tim100msAlivePeriodElapsedCallback()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Tim100msAlivePeriodElapsedCallback();
    }
}

void LegPurePid::SetGravityComp(const std::array<float, kMotorNum>& current)
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        gravity_comp[i] = current[i];
    }
}

bool LegPurePid::IsFrontMasterAxisDone() const
{
    return std::abs(now_height_.front - target_.front) < kInPositionThreshold &&
        std::abs(now_speed_.front) < kInSpeedThreshold;
}

bool LegPurePid::IsRearMasterAxisDone() const
{
    return std::abs(now_height_.rear - target_.rear) < kInPositionThreshold &&
        std::abs(now_speed_.rear) < kInSpeedThreshold;
}

bool LegPurePid::IsMasterAxisDone() const
{
    return IsFrontMasterAxisDone() &&
        IsRearMasterAxisDone();
}

void LegPurePidInteract::Init(float max_speed, const Homing& homing,
    const std::array<MotorParameters, Leg::kMotorNum>& running_params,
    float cross_couple_kp)
{
    LegPurePid::Init(max_speed, homing, running_params, cross_couple_kp);

    UsbRegister();
}

void LegPurePidInteract::TimCalculatePeriodElapsedCallback()
{
    UsbSetTarget();
    LegPurePid::TimCalculatePeriodElapsedCallback();
    UsbFeedback();
}

void LegPurePidInteract::UsbRegister()
{
    // 注意 Register() 的 tx/rx 是本板视角: 本板发反馈, 收指令
    Middleware::g_usb_communication_interface.Register(
        static_cast<uint8_t>(Middleware::CommFrameId::kLeg),
        &rx_buffer_, &tx_buffer_,
        static_cast<uint8_t>(sizeof(rx_buffer_)), static_cast<uint8_t>(sizeof(tx_buffer_)));
}

void LegPurePidInteract::UsbSetTarget()
{
    // 下行: 只有使能时才接受上位机目标, 失能时保持最后一帧目标
    if (enable_status_ == LegStatus::kEnable)
    {
        // 上位机直接下发腿高 (m), 向上为正; 组内两条腿取平均作为本组目标
        SetTarget(0.5f * (tx_buffer_.position[0] + tx_buffer_.position[1]),
                  0.5f * (tx_buffer_.position[2] + tx_buffer_.position[3]));

#ifdef ACTION_NEW
        // 设置最大速度
        SetMaxSpeed(tx_buffer_.speed);
#endif
    }
}

void LegPurePidInteract::UsbFeedback()
{
    // 校准完成前 offset_ 还是 0，算出来的是原始编码器角度，不是腿高；
    // 先不填，上位机看到的就是 0。
    if (GetStatus() != LegPurePid::Status::kRunning)
    {
        return;
    }

    // 上行: 回传腿高 (m) 与线速度 (m/s), 向上为正, 由通信中间件打包
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        const float direction = static_cast<float>(mechanical_.direction_sign[i]);
        const float radius   = mechanical_.equivalent_radius[i];
        // rx_buffer_.motor[i].position =
        //     direction * (motor_group_[i]->GetNowAngle() - offset_[i]) * radius;
        rx_buffer_.motor[i].position =
            direction * motor_group_[i]->GetNowAngle() * radius + initial_height_;
        rx_buffer_.motor[i].velocity = direction * motor_group_[i]->GetNowOmega() * radius;
    }
    rx_buffer_.front_completion_flag = IsFrontMasterAxisDone();
    rx_buffer_.rear_completion_flag = IsRearMasterAxisDone();
}

} // namespace Module
