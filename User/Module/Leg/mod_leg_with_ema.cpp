/**
* @file mod_leg_with_ema.cpp
* @author lyh
* @date 2026-11-30
* @brief 腿控制(EMA 目标跟踪版本): 4 个齿轮齿条, 前后两组各自同步
*
*/
#include "mod_leg.h"
#include "drv_math.h"

#include <algorithm>
#include <cmath>

#include "Communication_Interface.hpp"
#include "mid_config.h"

// 微秒转秒进率
#define US_TO_S     (1E-6)

namespace
{

// 平均速度下限 (EPSILON)
constexpr float kMinAverageSpeed = 0.01F;

// EMA 时间常数下限 (s)
constexpr float kMinEmaTau = 0.005F;

// 加速度上限下限 (m/s^2)
constexpr float kMinMaxAcceleration = 0.05F;

// 跟踪器跟随增益 K (1/s), 要求 K*dt < 1
constexpr float kFollowGain = 20.0F;

// 跟踪器到位位置阈值 (m)
constexpr float kSettlePositionEps = 2e-4F;

// 跟踪器到位速度阈值 (m/s)
constexpr float kSettleSpeedEps = 2e-3F;

// 运行阶段: 位置环 + 速度环
constexpr Device::MotorDjiC620::Parameters kRunningParams = {
    .pid_position = {
        .k_p = 20.0F, .k_i = 0.0F, .k_d = 0.0F
    },
    .pid_omega = {
        .k_p = 2.5F, .k_i = 0.0F, .k_d = 0.0F
    },
};

// 找限位阶段: 只用速度环
constexpr Device::MotorDjiC620::Parameters kHomingParams = {
    .pid_omega = {
        .k_p = 2.0F, .k_i = 0.0F, .k_d = 0.0F
    },
};

} // namespace

namespace Module
{

LegWithEma::LegWithEma(const std::array<Device::MotorDjiC620*, kMotorNum>& motors,
    const Mechanical& mechanical)
    : mechanical_(mechanical)
{
    motor_group_.lf = motors[0];
    motor_group_.rf = motors[1];
    motor_group_.lr = motors[2];
    motor_group_.rr = motors[3];

    // 获取当前时间戳
    prev_time_us_ = Device::DwtGetCurrentTimeUs();
}

LegWithEma::LegWithEma(const MotorGroup& motor_group, const Mechanical& mechanical)
    : motor_group_(motor_group), mechanical_(mechanical)
{
}

/**
 * @brief 初始化
 * @param average_speed 点到点的速度上限 (m/s)
 * @param homing 主动找限位参数
 * @param cross_couple_kp 交叉耦合刚度, 前后两组相同
 *
 */
void LegWithEma::Init(float average_speed, const Homing& homing, float cross_couple_kp)
{
    // 速度只接受正数, 非正数统一退回下限
    average_speed_ = average_speed > kMinAverageSpeed ? average_speed : kMinAverageSpeed;
    homing_ = homing;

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

void LegWithEma::TimCalculatePeriodElapsedCallback()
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
void LegWithEma::FiniteStateMachine()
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
void LegWithEma::EnterCalibrate()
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
bool LegWithEma::HomingStep()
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
            motor_group_[i]->Init(Device::MotorControlMethod::kPosition, kRunningParams);
            // motor_group_[i]->SetTargetPosition(offset_[i]);
            motor_group_[i]->SetTargetPosition(0.0f);
        }
    }

    return all_done;
}

// 进入运行: 零点已由下限位确定并平移到 initial_height_, 两组目标都从 0 开始
void LegWithEma::EnterRunning()
{

    // 切回运行时位置环, 同时清掉速度环积分与前馈
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Init(Device::MotorControlMethod::kPosition, kRunningParams);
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

    // 跟踪器从实测高度起步, 目标 0 会把腿平滑抬离限位
    ResetTracker(front_tracker_, now_height_.front);
    ResetTracker(rear_tracker_, now_height_.rear);
    // 时间戳同步, 避免首拍把进入 kRunning 之前的累计时间当成一个步长
    prev_time_us_ = Device::DwtGetCurrentTimeUs();

    status_ = Status::kRunning;
}

// 正常运行: 更新反馈 -> 跟踪目标 -> 计算输出
void LegWithEma::RunningStep()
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
void LegWithEma::EnterError()
{
    if (status_ == Status::kError) return;

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Init(Device::MotorControlMethod::kPosition, kRunningParams);
        motor_group_[i]->SetTargetPosition(motor_group_[i]->GetNowAngle());
        motor_group_[i]->SetFeedforwardOmega(0.0f);
        motor_group_[i]->SetFeedforwardCurrent(gravity_comp[i]);
    }

    status_ = Status::kError;
}

// 故障锁存: 停止更新目标, 只清速度前馈
void LegWithEma::ErrorStep()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->SetFeedforwardOmega(0.0f);
        motor_group_[i]->SetFeedforwardCurrent(gravity_comp[i]);
    }
}

// 4 台电机是否全部在线
bool LegWithEma::GetMotorAllEnabled() const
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

// 清空运动状态: 目标清零, 跟踪器回到 0, 输出清零
void LegWithEma::ResetMotion()
{
    target_ = {};

    ResetTracker(front_tracker_, 0.0f);
    ResetTracker(rear_tracker_, 0.0f);

    output_ = {};
}

void LegWithEma::UpdateData()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 电机转角换算成齿条直线高度 (m), 堵转点已由 ZeroEncoder 清零, 校准点对应 initial_height_
        // const float height = (motor_group_[i]->GetNowAngle() - offset_[i]) *
        //     mechanical_.direction_sign[i] * mechanical_.equivalent_radius[i];
        const float height = motor_group_[i]->GetNowAngle() *
            mechanical_.direction_sign[i] * mechanical_.equivalent_radius[i] + initial_height_;

        leg_height_[i] = height;

        // 前组 0/1, 后组重新编号为 0/1
        if (i < kGroupMotorNum)
        {
            cross_couple_front_.SetNow(height, i);
        }
        else
        {
            cross_couple_rear_.SetNow(height, i - kGroupMotorNum);
        }
    }

    // 获取各组当前平均高度
    cross_couple_front_.CalculateNowAverage();
    cross_couple_rear_.CalculateNowAverage();
    now_height_.front = cross_couple_front_.GetNowAverage();
    now_height_.rear = cross_couple_rear_.GetNowAverage();
}

void LegWithEma::CalculateOutput()
{
    // 计算实际时间差
    uint32_t curr_time_us = Device::DwtGetCurrentTimeUs();
    delta_time_us_ = curr_time_us - prev_time_us_;
    // 防止除以零
    if (delta_time_us_ == 0) delta_time_us_ = 1;
    const float delta_time_s = static_cast<float>(delta_time_us_ * US_TO_S);

    // 两组目标跟踪器各自按真实经过时间递推
    UpdateTracker(front_tracker_, target_.front, delta_time_s);
    UpdateTracker(rear_tracker_, target_.rear, delta_time_s);

    const float front_pos = front_tracker_.position;
    // 速度前馈直接取跟踪器速度状态, 不做相邻差分
    const float front_speed = front_tracker_.speed;

    const float rear_pos = rear_tracker_.position;
    const float rear_speed = rear_tracker_.speed;

    for (uint32_t i = 0; i < kGroupMotorNum; i++)
    {
        // 高度 -> 电机转角, direction_sign 的逆等于自身
        const float ratio = static_cast<float>(mechanical_.direction_sign[i]) /
            mechanical_.equivalent_radius[i];
        // output_.position_real[i] = front_pos * ratio + offset_[i];
        output_.position_real[i] = (front_pos - initial_height_) * ratio;
        output_.speed_kff[i] = front_speed * ratio;
    }

    for (uint32_t i = kGroupMotorNum; i < kMotorNum; i++)
    {
        const float ratio = static_cast<float>(mechanical_.direction_sign[i]) /
            mechanical_.equivalent_radius[i];
        // output_.position_real[i] = rear_pos * ratio + offset_[i];
        output_.position_real[i] = (rear_pos - initial_height_) * ratio;
        output_.speed_kff[i] = rear_speed * ratio;
    }

    // 交叉耦合补偿, 两组各算各的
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

    // 记录时间
    prev_time_us_ = curr_time_us;
}

// 跟踪器复位: 平滑目标、参考位置、最近目标都设为 position, 速度清零
void LegWithEma::ResetTracker(Tracker& tracker, float position)
{
    tracker.smoothed_target = position;
    tracker.position = position;
    tracker.speed = 0.0f;
    tracker.target = position;
}

// 跟踪器递推: 目标 -> EMA -> 受速度与加速度约束的状态
void LegWithEma::UpdateTracker(Tracker& tracker, float target, float dt)
{
    // 1. 记录本拍目标
    tracker.target = target;

    // 2. EMA 平滑目标
    const float alpha = dt / (ema_tau_ + dt);
    tracker.smoothed_target += alpha * (target - tracker.smoothed_target);

    // 3. 跟随误差
    const float error = tracker.smoothed_target - tracker.position;

    // 4. 期望速度: 速度上限、线性跟随段、与加速度匹配的减速段, 三者取小
    const float desired_speed = std::copysign(
        std::min({average_speed_, kFollowGain * std::abs(error),
            std::sqrt(2.0f * max_acceleration_ * std::abs(error))}),
        error);

    // 5. 速度限变化率
    const float max_speed_step = max_acceleration_ * dt;
    tracker.speed += std::clamp(desired_speed - tracker.speed, -max_speed_step, max_speed_step);

    // 6. 位置积分
    tracker.position += tracker.speed * dt;

    // 7. 到位吸附
    if (IsTrackerSettled(tracker))
    {
        tracker.smoothed_target = tracker.target;
        tracker.position = tracker.target;
        tracker.speed = 0.0f;
    }
}

// 已吸附到最近一次递推的目标
bool LegWithEma::IsTrackerSettled(const Tracker& tracker) const
{
    return std::abs(tracker.target - tracker.smoothed_target) < kSettlePositionEps &&
        std::abs(tracker.target - tracker.position) < kSettlePositionEps &&
        std::abs(tracker.speed) < kSettleSpeedEps;
}

// 参数合法化
void LegWithEma::ParamValidation()
{
    using namespace Driver;

    // MathConstrain 不处理 NaN, 先挡掉非有限值
    if (!std::isfinite(target_.front)) target_.front = 0.0f;
    if (!std::isfinite(target_.rear)) target_.rear = 0.0f;
    MathConstrain(&target_.front, 0.0f, mechanical_.max_height.front);
    MathConstrain(&target_.rear, 0.0f, mechanical_.max_height.rear);

    average_speed_ = std::abs(average_speed_);
    if (!std::isfinite(average_speed_) || average_speed_ < kMinAverageSpeed)
    {
        average_speed_ = kMinAverageSpeed;
    }

    ema_tau_ = std::abs(ema_tau_);
    if (!std::isfinite(ema_tau_) || ema_tau_ < kMinEmaTau)
    {
        ema_tau_ = kMinEmaTau;
    }

    max_acceleration_ = std::abs(max_acceleration_);
    if (!std::isfinite(max_acceleration_) || max_acceleration_ < kMinMaxAcceleration)
    {
        max_acceleration_ = kMinMaxAcceleration;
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

void LegWithEma::OutputToMotor()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 设置重力补偿
        motor_group_[i]->SetFeedforwardCurrent(gravity_comp[i]);

        // 设置速度前馈
        motor_group_[i]->SetFeedforwardOmega(output_.speed_kff[i]);

        // 设置位置目标
        motor_group_[i]->SetTargetPosition(output_.position_real[i]);
    }
}

// 限制实际速度: 位置环输出与速度前馈各自不超过 2 倍平均速度
void LegWithEma::LimitOutput()
{
    using namespace Driver;

    // 实际高度速度上限 (m/s)
    const float max_height_speed = 2.0f * std::abs(average_speed_);

    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        // 高度速度 -> 输出轴角速度 (rad/s), 上限与方向无关
        const float max_omega = max_height_speed / mechanical_.equivalent_radius[i];

        // 速度前馈 (含交叉耦合补偿) 限幅
        MathConstrain(&output_.speed_kff[i], -max_omega, max_omega);

        // 位置环输出即速度目标, 同样限幅; 这里恒为正值
        motor_group_[i]->pid_position.SetOutMax(max_omega);
    }
}

void LegWithEma::Tim100msAlivePeriodElapsedCallback()
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        motor_group_[i]->Tim100msAlivePeriodElapsedCallback();
    }
}

void LegWithEma::SetGravityComp(const std::array<float, kMotorNum>& current)
{
    for (uint32_t i = 0; i < kMotorNum; i++)
    {
        gravity_comp[i] = current[i];
    }
}

bool LegWithEma::IsFrontMasterAxisDone() const
{
    return IsTrackerSettled(front_tracker_);
}

bool LegWithEma::IsRearMasterAxisDone() const
{
    return IsTrackerSettled(rear_tracker_);
}

bool LegWithEma::IsMasterAxisDone() const
{
    return IsFrontMasterAxisDone() &&
        IsRearMasterAxisDone();
}

void LegWithEmaInteract::Init(float average_speed, const Homing& homing, float cross_couple_kp)
{
    LegWithEma::Init(average_speed, homing, cross_couple_kp);

    UsbRegister();
}

void LegWithEmaInteract::TimCalculatePeriodElapsedCallback()
{
    UsbSetTarget();
    LegWithEma::TimCalculatePeriodElapsedCallback();
    UsbFeedback();
}

void LegWithEmaInteract::UsbRegister()
{
    // 注意 Register() 的 tx/rx 是本板视角: 本板发反馈, 收指令
    Middleware::g_usb_communication_interface.Register(
        static_cast<uint8_t>(Middleware::CommFrameId::kLeg),
        &rx_buffer_, &tx_buffer_,
        static_cast<uint8_t>(sizeof(rx_buffer_)), static_cast<uint8_t>(sizeof(tx_buffer_)));
}

void LegWithEmaInteract::UsbSetTarget()
{
    // 下行: 只有使能时才接受上位机目标, 失能时保持最后一帧目标
    if (enable_status_ == LegStatus::kEnable)
    {
        // 上位机直接下发腿高 (m), 向上为正; 组内两条腿取平均作为本组目标
        SetTarget(0.5f * (tx_buffer_.position[0] + tx_buffer_.position[1]),
                  0.5f * (tx_buffer_.position[2] + tx_buffer_.position[3]));

        // // 设置速度
        // SetAverageSpeed(tx_buffer_.speed);
    }
}

void LegWithEmaInteract::UsbFeedback()
{
    // 校准完成前 offset_ 还是 0，算出来的是原始编码器角度，不是腿高；
    // 先不填，上位机看到的就是 0。
    if (GetStatus() != LegWithEma::Status::kRunning)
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
