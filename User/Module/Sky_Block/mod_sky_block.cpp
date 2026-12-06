/**
 * @file mod_sky_block.cpp
 * @brief Sky Block 直接调用实现
 */

#include "mod_sky_block.h"

#include <cstddef>
#include <cstdint>

#include "Communication_Interface.hpp"
#include "mid_config.h"

namespace Module
{

/**
 * @brief 构造: 只绑定电机句柄, 不做硬件初始化
 * @param big_arm 大臂电机(C610)
 * @param small_arm 小臂电机(C620)
 * @param gripper 夹爪电机(C610)
 */
SkyBlock::SkyBlock(
    Device::MotorDjiC610 &big_arm,
    Device::MotorDjiC620 &small_arm,
    Device::MotorDjiC610 &gripper)
    : big_arm_(&big_arm),
      small_arm_(&small_arm),
      gripper_(&gripper)
{
}

/**
 * @brief 初始化: 校验硬件, 记录初始偏移, 电机置电流 0, 启动舵机 PWM, 然后开始三轴找限位
 * @param hardware 手腕舵机硬件绑定
 * @return true 初始化成功并已启动找限位; false 参数或电机对象无效
 */
bool SkyBlock::Init(const HardwareConfig &hardware)
{
    Initialized = false;

    // 舵机参数与三路电机对象都必须有效
    if (hardware.Wrist_Timer == nullptr ||
        hardware.Wrist_Channel == 0 ||
        hardware.Wrist_Min_Pulse_Us >= hardware.Wrist_Max_Pulse_Us ||
        big_arm_ == nullptr ||
        small_arm_ == nullptr ||
        gripper_ == nullptr ||
        !big_arm_->IsInitialized() ||
        !small_arm_->IsInitialized() ||
        !gripper_->IsInitialized())
    {
        return false;
    }

    Hardware = hardware;
    // 方向符号归一化成 ±1
    BigArm.Direction_Sign = BigArm.Direction_Sign >= 0.0f ? 1.0f : -1.0f;
    SmallArm.Direction_Sign = SmallArm.Direction_Sign >= 0.0f ? 1.0f : -1.0f;
    Gripper.Direction_Sign = Gripper.Direction_Sign >= 0.0f ? 1.0f : -1.0f;

    // 清空运行状态
    BigArm_State = {};
    SmallArm_State = {};
    Gripper_State = {};

    // 先记一份当前角度, 找限位完成后会被堵转点覆盖
    BigArm_State.Offset_Rad = big_arm_->GetPosition();
    SmallArm_State.Offset_Rad = small_arm_->GetPosition();
    Gripper_State.Offset_Rad = gripper_->GetPosition();

    // 找限位前先让电机不出力
    big_arm_->SetControlMethod(Device::MotorControlMethod::kCurrent);
    big_arm_->SetTargetCurrent(0.0f);
    small_arm_->SetControlMethod(Device::MotorControlMethod::kCurrent);
    small_arm_->SetTargetCurrent(0.0f);
    gripper_->SetControlMethod(Device::MotorControlMethod::kCurrent);
    gripper_->SetTargetCurrent(0.0f);

    Wrist_Servo.Init(
        hardware.Wrist_Timer,
        hardware.Wrist_Channel,
        hardware.Wrist_Min_Pulse_Us,
        hardware.Wrist_Max_Pulse_Us);

    if (Wrist_Servo.Get_State() !=
            Class_Servo_Base::Enum_Servo_State::Servo_State_Enable ||
        HAL_TIM_PWM_Start(hardware.Wrist_Timer, hardware.Wrist_Channel) != HAL_OK)
    {
        return false;
    }

    Wrist_Servo.Set_Normalized_Position(hardware.Wrist_Safe_Position);

    Initialized = true;
    interact_.Init(this);
    Calibrate_All();
    return true;
}

/**
 * @brief 设定大臂目标高度, 超界钳制
 * @param height_mm 目标高度, mm
 * @return true 已接受
 */
bool SkyBlock::Move_BigArm_To(float height_mm)
{
    if (!Initialized || !std::isfinite(height_mm))
    {
        return false;
    }

    height_mm = height_mm < BigArm.Min_Mm
        ? BigArm.Min_Mm
        : (height_mm > BigArm.Max_Mm ? BigArm.Max_Mm : height_mm);

    BigArm_State.Target_Output = height_mm;
    BigArm_State.Control_Enabled = true;
    return true;
}

/**
 * @brief 设定小臂目标角度, 超界钳制
 * @param angle_deg 目标角度, deg, 水平为 0
 * @return true 已接受
 */
bool SkyBlock::Move_SmallArm_To(float angle_deg)
{
    if (!Initialized || !std::isfinite(angle_deg))
    {
        return false;
    }

    angle_deg = angle_deg < SmallArm.Min_Angle_Deg
        ? SmallArm.Min_Angle_Deg
        : (angle_deg > SmallArm.Max_Angle_Deg ? SmallArm.Max_Angle_Deg : angle_deg);

    SmallArm_State.Target_Output = angle_deg * PI / 180.0f;
    SmallArm_State.Control_Enabled = true;
    return true;
}

/**
 * @brief 设定手腕舵机归一化位置, 超界钳制
 * @param normalized_position 0 对应最小脉宽, 1 对应最大脉宽
 * @return true 已接受
 */
bool SkyBlock::Set_Wrist_Position(float normalized_position)
{
    if (!Initialized || !std::isfinite(normalized_position))
    {
        return false;
    }

    normalized_position = normalized_position < 0.0f
        ? 0.0f
        : (normalized_position > 1.0f ? 1.0f : normalized_position);
    Wrist_Servo.Set_Normalized_Position(normalized_position);
    return true;
}

/**
 * @brief 设定夹爪目标位置, 超界钳制
 * @param position_mm 目标位置, mm
 * @return true 已接受
 */
bool SkyBlock::Move_Gripper_To(float position_mm)
{
    if (!Initialized || !std::isfinite(position_mm))
    {
        return false;
    }

    position_mm = position_mm < Gripper.Min_Mm
        ? Gripper.Min_Mm
        : (position_mm > Gripper.Max_Mm ? Gripper.Max_Mm : position_mm);

    Gripper_State.Target_Output = position_mm;
    Gripper_State.Control_Enabled = true;
    return true;
}

/**
 * @brief 三轴同时进入找限位; 小臂临时切换校准速度环 kp
 * @return true 已进入找限位
 */
bool SkyBlock::Calibrate_All()
{
    if (!Initialized)
    {
        return false;
    }

    BigArm_State.Calibrated = false;
    BigArm_State.Calibration_Active = true;
    BigArm_State.Control_Enabled = false;

    // 小臂找限位前记录运行阶段的速度环 kp, 临时换成较低增益
    if (!SmallArm_State.Calibration_Active)
    {
        SmallArm_Speed_Kp_Running = small_arm_->pid_omega.GetKp();
        small_arm_->pid_omega.SetKP(SmallArm.Calibration_Speed_Kp);
    }
    SmallArm_State.Calibrated = false;
    SmallArm_State.Calibration_Active = true;
    SmallArm_State.Control_Enabled = false;

    Gripper_State.Calibrated = false;
    Gripper_State.Calibration_Active = true;
    Gripper_State.Control_Enabled = false;
    return true;
}

/**
 * @brief 停止找限位与控制: 三路电机切电流 0, 手腕回安全位
 */
void SkyBlock::Stop_All()
{
    if (!Initialized)
    {
        return;
    }

    // 找限位中途停止时把小臂速度环 kp 还原
    if (SmallArm_State.Calibration_Active)
    {
        small_arm_->pid_omega.SetKP(SmallArm_Speed_Kp_Running);
    }

    BigArm_State.Calibration_Active = false;
    SmallArm_State.Calibration_Active = false;
    Gripper_State.Calibration_Active = false;
    BigArm_State.Control_Enabled = false;
    SmallArm_State.Control_Enabled = false;
    Gripper_State.Control_Enabled = false;

    big_arm_->SetControlMethod(Device::MotorControlMethod::kCurrent);
    big_arm_->SetTargetCurrent(0.0f);
    small_arm_->SetControlMethod(Device::MotorControlMethod::kCurrent);
    small_arm_->SetTargetCurrent(0.0f);
    gripper_->SetControlMethod(Device::MotorControlMethod::kCurrent);
    gripper_->SetTargetCurrent(0.0f);

    Wrist_Servo.Set_Normalized_Position(Hardware.Wrist_Safe_Position);
}

/**
 * @brief 1ms 入口, 转交交互层(目标 -> 计算 -> 反馈)
 */
void SkyBlock::TimCalculate1msCallback()
{
    interact_.TimCalculate1msCallback();
}

/**
 * @brief 100ms 入口: 三路电机掉线检测
 */
void SkyBlock::TimAlive100msCallback()
{
    big_arm_->Tim100msAlivePeriodElapsedCallback();
    small_arm_->Tim100msAlivePeriodElapsedCallback();
    gripper_->Tim100msAlivePeriodElapsedCallback();
}

/**
 * @brief 1ms 主计算: 更新反馈 -> 找限位 -> 重力补偿 -> 下发目标
 */
void SkyBlock::Calculate()
{
    if (!Initialized)
    {
        return;
    }

    Update_Feedback();

    // 哪个轴在找限位就推进哪个轴, 与其它轴互不影响
    if (BigArm_State.Calibration_Active)
    {
        Update_BigArm_Calibration();
    }
    if (SmallArm_State.Calibration_Active)
    {
        Update_SmallArm_Calibration();
    }
    if (Gripper_State.Calibration_Active)
    {
        Update_Gripper_Calibration();
    }

    Apply_Gravity_Compensation();
    Calculate_Motors();
}

/**
 * @brief 刷新三路电机反馈并换算成本模块的工程单位
 */
void SkyBlock::Update_Feedback()
{
    big_arm_->UpdateFeedback();
    small_arm_->UpdateFeedback();
    gripper_->UpdateFeedback();
    Update_BigArm_Feedback();
    Update_SmallArm_Feedback();
    Update_Gripper_Feedback();
}

/**
 * @brief 大臂: 相对零点角度 -> mm
 */
void SkyBlock::Update_BigArm_Feedback()
{
    BigArm_State.Current_Rad =
        (big_arm_->GetPosition() - BigArm_State.Offset_Rad) *
        BigArm.Direction_Sign;
    BigArm_State.Current_Speed_Radps =
        big_arm_->GetSpeed() * BigArm.Direction_Sign;
    BigArm_State.Current_Output =
        BigArm_State.Current_Rad * BigArm.Mm_Per_Motor_Rad;
    BigArm_State.Current_Speed_Output =
        BigArm_State.Current_Speed_Radps * BigArm.Mm_Per_Motor_Rad;
}

/**
 * @brief 小臂: 相对堵转点角度 + Stop_Angle_Deg -> 关节角
 */
void SkyBlock::Update_SmallArm_Feedback()
{
    // 与大臂/夹爪一致: 相对校准堵转点 Offset_Rad 求增量, 本上电周期内自洽;
    // 堵转点对应的关节角度为 Stop_Angle_Deg, 据此还原绝对关节坐标
    const float motor_relative_rad =
        (small_arm_->GetPosition() - SmallArm_State.Offset_Rad) *
        SmallArm.Direction_Sign;
    const float motor_relative_speed_radps =
        small_arm_->GetSpeed() * SmallArm.Direction_Sign;
    const float arm_rad_per_motor_rad =
        SmallArm.Arm_Deg_Per_Motor_Rad * PI / 180.0f;
    const float stop_angle_rad = SmallArm.Stop_Angle_Deg * PI / 180.0f;

    SmallArm_State.Current_Rad = motor_relative_rad;
    SmallArm_State.Current_Speed_Radps = motor_relative_speed_radps;
    SmallArm_State.Current_Output =
        motor_relative_rad * arm_rad_per_motor_rad + stop_angle_rad;
    SmallArm_State.Current_Speed_Output =
        motor_relative_speed_radps * arm_rad_per_motor_rad;
}

/**
 * @brief 夹爪: 相对零点角度 -> mm
 */
void SkyBlock::Update_Gripper_Feedback()
{
    Gripper_State.Current_Rad =
        (gripper_->GetPosition() - Gripper_State.Offset_Rad) *
        Gripper.Direction_Sign;
    Gripper_State.Current_Speed_Radps =
        gripper_->GetSpeed() * Gripper.Direction_Sign;
    Gripper_State.Current_Output =
        Gripper_State.Current_Rad * Gripper.Mm_Per_Motor_Rad;
    Gripper_State.Current_Speed_Output =
        Gripper_State.Current_Speed_Radps * Gripper.Mm_Per_Motor_Rad;
}

/**
 * @brief 重力补偿: 大臂恒定前馈, 小臂按 cos(关节角) 前馈, 均只在已校准且非找限位时输出
 */
void SkyBlock::Apply_Gravity_Compensation()
{
    const float big_arm_current =
        Gravity.BigArm_Enabled &&
                BigArm_State.Calibrated &&
                !BigArm_State.Calibration_Active
            ? Gravity.BigArm_Offset_A
            : 0.0f;
    big_arm_->SetFeedforwardCurrent(big_arm_current);

    const float small_arm_current =
        Gravity.SmallArm_Enabled &&
                SmallArm_State.Calibrated &&
                !SmallArm_State.Calibration_Active
            ? Gravity.SmallArm_Cos_Gain_A *
                std::cos(SmallArm_State.Current_Output)
            : 0.0f;
    small_arm_->SetFeedforwardCurrent(small_arm_current);
}

/**
 * @brief 三轴全程位置环: 校准完成后只下发位置目标, 运行期不再切换控制环路
 *        接近速度由电机 pid_position.out_max 限制, 接近目标时按 k_p 线性减速;
 *        找限位阶段不在这里设模式, 由电机 Calibrate() 用速度环完成
 */
void SkyBlock::Calculate_Motors()
{

    if (!BigArm_State.Calibration_Active &&
        BigArm_State.Control_Enabled &&
        BigArm_State.Calibrated)
    {
        const float target_rad =
            BigArm_State.Offset_Rad +
            BigArm.Direction_Sign * BigArm_State.Target_Output /
                BigArm.Mm_Per_Motor_Rad;

        big_arm_->SetControlMethod(Device::MotorControlMethod::kPosition);
        big_arm_->SetTargetPosition(target_rad);
    }

    if (!SmallArm_State.Calibration_Active &&
        SmallArm_State.Control_Enabled &&
        SmallArm_State.Calibrated)
    {
        const float arm_rad_per_motor_rad =
            SmallArm.Arm_Deg_Per_Motor_Rad * PI / 180.0f;
        const float stop_angle_rad = SmallArm.Stop_Angle_Deg * PI / 180.0f;
        // 目标关节角 -> 相对堵转点的电机增量
        const float target_rad =
            SmallArm_State.Offset_Rad +
            SmallArm.Direction_Sign *
                (SmallArm_State.Target_Output - stop_angle_rad) /
                arm_rad_per_motor_rad;

        small_arm_->SetControlMethod(Device::MotorControlMethod::kPosition);
        small_arm_->SetTargetPosition(target_rad);
    }

    if (!Gripper_State.Calibration_Active &&
        Gripper_State.Control_Enabled &&
        Gripper_State.Calibrated)
    {
        const float target_rad =
            Gripper_State.Offset_Rad +
            Gripper.Direction_Sign * Gripper_State.Target_Output /
                Gripper.Mm_Per_Motor_Rad;

        gripper_->SetControlMethod(Device::MotorControlMethod::kPosition);
        gripper_->SetTargetPosition(target_rad);
    }

    big_arm_->Calculate();
    small_arm_->Calculate();
    gripper_->Calculate();
}

/**
 * @brief 大臂找限位: 完成后 Offset_Rad 即堵转点, 目标置 0
 * @return true 本拍完成找限位
 */
bool SkyBlock::Update_BigArm_Calibration()
{
    if (!big_arm_->Calibrate(BigArm.Calibration, BigArm_State.Offset_Rad))
    {
        return false;
    }
    BigArm_State.Target_Output = 0.0f;
    BigArm_State.Calibrated = true;
    BigArm_State.Calibration_Active = false;
    BigArm_State.Control_Enabled = true;
    Update_BigArm_Feedback();
    return true;
}

/**
 * @brief 小臂找限位: 完成后恢复速度环 kp, Offset_Rad 即堵转点, 目标取当前角度
 * @return true 本拍完成找限位
 */
bool SkyBlock::Update_SmallArm_Calibration()
{
    if (!small_arm_->Calibrate(SmallArm.Calibration, SmallArm_State.Offset_Rad))
    {
        return false;
    }
    // 找限位结束, 恢复运行阶段的速度环 kp
    small_arm_->pid_omega.SetKP(SmallArm_Speed_Kp_Running);
    SmallArm_State.Calibrated = true;
    SmallArm_State.Calibration_Active = false;
    Update_SmallArm_Feedback();
    // 零点即校准端点: 校准结束后目标取当前角度(约 0), 原地保持。
    SmallArm_State.Target_Output = SmallArm_State.Current_Output;
    SmallArm_State.Control_Enabled = true;
    return true;
}

/**
 * @brief 夹爪找限位: 完成后 Offset_Rad 即堵转点, 目标置 0
 * @return true 本拍完成找限位
 */
bool SkyBlock::Update_Gripper_Calibration()
{
    if (!gripper_->Calibrate(Gripper.Calibration, Gripper_State.Offset_Rad))
    {
        return false;
    }
    Gripper_State.Target_Output = 0.0f;
    Gripper_State.Calibrated = true;
    Gripper_State.Calibration_Active = false;
    Gripper_State.Control_Enabled = true;
    Update_Gripper_Feedback();
    return true;
}

/**
 * @brief 绑定所属天块并注册通信帧
 * @param sky_block 所属天块对象
 */
void SkyBlockInteract::Init(SkyBlock *sky_block)
{
    sky_block_ = sky_block;
    if (sky_block_ == nullptr)
    {
        return;
    }

    UsbRegister();
}

/**
 * @brief 1ms 入口: 下发目标 -> 天块计算 -> 回传反馈
 */
void SkyBlockInteract::TimCalculate1msCallback()
{
    if (sky_block_ == nullptr)
    {
        return;
    }

    UsbSetTarget();
    sky_block_->Calculate();
    UsbFeedback();
}

/**
 * @brief 注册天块的上下行帧(帧 id = CommFrameId::kSkyBlock)
 */
void SkyBlockInteract::UsbRegister()
{
    Middleware::g_usb_communication_interface.Register(
        static_cast<uint8_t>(Middleware::CommFrameId::kSkyBlock),
        &rx_buffer_,
        &tx_buffer_,
        static_cast<uint8_t>(sizeof(rx_buffer_)),
        static_cast<uint8_t>(sizeof(tx_buffer_)));
}

/**
 * @brief 把 tx_buffer_ 的四路目标写入天块, 每拍一次, 不做去重
 */
void SkyBlockInteract::UsbSetTarget()
{
    // 每拍无条件下发, 不做去重缓存; 非法值和限幅由各 Move_* / Set_Wrist_Position 内部处理
    sky_block_->Move_BigArm_To(tx_buffer_.big_arm_target_mm);
    sky_block_->Move_SmallArm_To(tx_buffer_.small_arm_target_deg);
    sky_block_->Set_Wrist_Position(tx_buffer_.wrist_target);
    sky_block_->Move_Gripper_To(tx_buffer_.gripper_target_mm);
}

/**
 * @brief 把天块反馈写入 rx_buffer_; 三轴未全部校准前不填
 */
void SkyBlockInteract::UsbFeedback()
{
    // 校准完成前反馈零点还会被改写，位置没有意义；先不填，上位机看到的就是 0。
    if (!sky_block_->Is_Calibrated())
    {
        return;
    }

    rx_buffer_.big_arm.position = sky_block_->Get_BigArm_Position_Mm();
    rx_buffer_.big_arm.velocity = sky_block_->Get_BigArm_Speed_Mmps();
    rx_buffer_.small_arm.position = sky_block_->Get_SmallArm_Angle_Deg();
    rx_buffer_.small_arm.velocity = sky_block_->Get_SmallArm_Speed_Degps();
    rx_buffer_.gripper.position = sky_block_->Get_Gripper_Position_Mm();
    rx_buffer_.gripper.velocity = sky_block_->Get_Gripper_Speed_Mmps();
}

} // namespace Module
