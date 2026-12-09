/**
 * @file mod_sky_block.h
 * @brief Sky Block：大臂、小臂、手腕、夹爪
 */

#ifndef MOD_SKY_BLOCK_H
#define MOD_SKY_BLOCK_H

#include <cmath>
#include <cstdint>

#include "main.h"
#include "dvc_ds_servo.h"
#include "dvc_motor_dji.h"

namespace Module
{

class SkyBlock;

#pragma pack(push, 1)
// 下行帧: 上位机 -> 本板, 帧 id = CommFrameId::kSkyBlock(4), 16 字节
struct SkyBlockTx
{
    // 大臂目标高度, mm
    float big_arm_target_mm;
    // 小臂目标角度, deg, 水平为 0
    float small_arm_target_deg;
    // 手腕舵机归一化位置, [0, 1] 对应最小/最大脉宽
    float wrist_target;
    // 夹爪目标位置, mm
    float gripper_target_mm;
};

// 上行帧: 本板 -> 上位机, 24 字节, 三路电机反馈
struct SkyBlockRx
{
    // 大臂: position mm / velocity mm/s
    Device::MotorFeedbackFrame big_arm;
    // 小臂: position deg / velocity deg/s
    Device::MotorFeedbackFrame small_arm;
    // 夹爪: position mm / velocity mm/s
    Device::MotorFeedbackFrame gripper;
};
#pragma pack(pop)

/**
 * @brief 天块的上位机交互: 注册上下行帧, 下发目标, 回传反馈
 *        由 SkyBlock 内部持有, 不单独实例化
 */
class SkyBlockInteract
{
public:
    SkyBlockInteract() = default;
    SkyBlockInteract(const SkyBlockInteract &) = delete;
    SkyBlockInteract &operator=(const SkyBlockInteract &) = delete;

    /**
     * @brief 绑定所属天块并注册通信帧
     * @param sky_block 所属天块对象
     */
    void Init(SkyBlock *sky_block);

    /**
     * @brief 1ms 入口: 下发目标 -> 天块计算 -> 回传反馈
     */
    void TimCalculate1msCallback();

    // 下行目标缓冲, 通信中间件直接写入; 上电默认手腕目标为 0.46
    SkyBlockTx tx_buffer_{ .wrist_target = 0.46f };
    // 上行反馈缓冲, 通信中间件直接读取
    SkyBlockRx rx_buffer_{};

private:
    SkyBlock *sky_block_ = nullptr;

    // 注册本模块的上下行帧
    void UsbRegister();
    // 把 tx_buffer_ 的目标写入天块(每拍一次, 无限幅去重)
    void UsbSetTarget();
    // 把天块反馈写入 rx_buffer_(校准完成前不填)
    void UsbFeedback();
};

/**
 * @brief 天块控制: 大臂/小臂/夹爪三路电机 + 手腕舵机
 *
 * 三路电机上电后先速度环找限位, 校准完成后全程位置环;
 * 校准堵转点作为该轴的零点, 目标/反馈均以机械零点为基准换算成 mm 或 deg。
 * 上位机交互由内部 SkyBlockInteract 完成(帧 id = 4)。
 */
class SkyBlock
{
public:
    // 手腕舵机的硬件绑定
    struct HardwareConfig
    {
        // PWM 定时器句柄
        TIM_HandleTypeDef *Wrist_Timer = nullptr;
        // PWM 通道
        uint32_t Wrist_Channel = 0;
        // 归一化位置 0 对应的脉宽, us
        uint16_t Wrist_Min_Pulse_Us = 500;
        // 归一化位置 1 对应的脉宽, us
        uint16_t Wrist_Max_Pulse_Us = 2500;
        // 安全位, 上电/停车时使用
        float Wrist_Safe_Position = 0.5f;
    };

    SkyBlock(
        Device::MotorDjiC610 &big_arm,
        Device::MotorDjiC620 &small_arm,
        Device::MotorDjiC610 &gripper);

    /**
     * @brief 初始化电机、手腕舵机并注册通信帧, 随后启动三轴找限位
     * @param hardware 手腕舵机硬件绑定
     * @return true 初始化成功
     */
    bool Init(const HardwareConfig &hardware);

    // 1ms 入口(由 Chariot 在 TIM5 回调中调用)
    void TimCalculate1msCallback();
    // 100ms 入口: 三路电机掉线检测
    void TimAlive100msCallback();

    // 设定大臂目标高度 (mm), 超界钳制
    bool Move_BigArm_To(float height_mm);
    // 设定小臂目标角度 (deg, 水平为 0), 超界钳制
    bool Move_SmallArm_To(float angle_deg);
    // 直接设定手腕舵机归一化位置, 超界钳制
    bool Set_Wrist_Position(float normalized_position);
    // 设定夹爪目标位置 (mm), 超界钳制
    bool Move_Gripper_To(float position_mm);
    // 三轴同时进入找限位
    bool Calibrate_All();

    // 停止找限位与控制, 三路电机切电流 0, 手腕回安全位
    void Stop_All();

    bool Is_Initialized() const { return Initialized; }

    // 三轴全部校准完成
    bool Is_Calibrated() const;

    float Get_BigArm_Position_Mm() const;
    float Get_BigArm_Speed_Mmps() const;
    float Get_BigArm_Target_Mm() const;
    float Get_SmallArm_Angle_Deg() const;
    float Get_SmallArm_Speed_Degps() const;
    float Get_SmallArm_Target_Deg() const;
    float Get_Gripper_Position_Mm() const;
    float Get_Gripper_Speed_Mmps() const;
    float Get_Gripper_Target_Mm() const;

private:
    friend class SkyBlockInteract;

    bool Is_BigArm_Calibrated() const { return BigArm_State.Calibrated; }
    bool Is_SmallArm_Calibrated() const { return SmallArm_State.Calibrated; }
    bool Is_Gripper_Calibrated() const { return Gripper_State.Calibrated; }

    // 大臂(齿条)参数
    struct BigArmConfig
    {
        // 高度 mm 每 C610 输出轴 rad
        float Mm_Per_Motor_Rad = 22.941176f;
        // 方向符号, 使"高度增大"对应正方向
        float Direction_Sign = -1.0f;
        // 目标高度范围, mm
        float Min_Mm = 0.0f;
        float Max_Mm = 380.0f;
        // 找限位参数: 速度模式, 堵转判据为速度低于阈值并保持消抖时间
        Device::CalibrateParams Calibration = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            .motion_value = 0.5f,
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            .detect_threshold = 0.1f,
            .debounce_us = 20000,
        };
    };

    // 小臂参数
    struct SmallArmConfig
    {
        // 关节角度 deg 每 C620 输出轴 rad
        float Arm_Deg_Per_Motor_Rad = 56.25f;
        // 方向符号
        float Direction_Sign = -1.0f;
        // 目标角度范围, deg, 水平为 0
        float Min_Angle_Deg = -90.0f;
        float Max_Angle_Deg = 90.0f;
        // 校准堵转点对应的关节角度: 堵转时 Offset_Rad 记零点, 再加上这个角度得到关节坐标
        // 实测水平位置读 -8°, 即堵转点相对水平为 +98°
        // float Stop_Angle_Deg = 98.0f;
        float Stop_Angle_Deg = 68.0f;
        // 找限位期间速度环临时使用的 kp, 校准完成后恢复运行参数
        float Calibration_Speed_Kp = 1.4f;
        // 找限位参数: 速度模式, 向负方向顶到限位
        Device::CalibrateParams Calibration = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            .motion_value = -3.0f,
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            .detect_threshold = 0.1f,
            .debounce_us = 20000,
        };
    };

    // 夹爪(齿条)参数
    struct GripperConfig
    {
        // 位置 mm 每 C610 输出轴 rad
        float Mm_Per_Motor_Rad = 24.0f;
        // 方向符号
        float Direction_Sign = -1.0f;
        // 目标位置范围, mm
        float Min_Mm = 0.0f;
        float Max_Mm = 60.0f;
        // 找限位参数
        Device::CalibrateParams Calibration = {
            .motion_mode = Device::CalibrateMotionMode::kSpeed,
            .motion_value = 3.0f,
            .detect_mode = Device::CalibrateDetectMode::kSpeed,
            .detect_threshold = 0.1f,
            .debounce_us = 20000,
        };
    };

    // 重力补偿参数: 仅在已校准且不在找限位时输出
    struct GravityCompensationConfig
    {
        bool BigArm_Enabled = true;
        bool SmallArm_Enabled = true;
        // 大臂恒定补偿电流, A
        float BigArm_Offset_A = -0.76f;
        // 小臂补偿电流系数, A, 前馈 = 系数 * cos(当前关节角)
        float SmallArm_Cos_Gain_A = -2.4f;
    };

    // 单轴运行时状态
    struct AxisState
    {
        // 角度零点(输出轴 rad): 校准堵转点
        float Offset_Rad = 0.0f;
        // 相对零点的电机角, rad
        float Current_Rad = 0.0f;
        // 相对零点的电机角速度, rad/s
        float Current_Speed_Radps = 0.0f;
        // 换算后的实际量(大臂 mm / 小臂 臂弧度 / 夹爪 mm)
        float Current_Output = 0.0f;
        // 换算后的速度
        float Current_Speed_Output = 0.0f;
        // 目标量, 单位同上
        float Target_Output = 0.0f;
        // 校准完成
        bool Calibrated = false;
        // 正在找限位
        bool Calibration_Active = false;
        // 已允许运动(校准完成或上位机下发过目标)
        bool Control_Enabled = false;
    };

    // 三路电机, 由外部 Device::g_motor 提供, 生命周期长于本对象
    Device::MotorDjiC610 *big_arm_ = nullptr;
    Device::MotorDjiC620 *small_arm_ = nullptr;
    Device::MotorDjiC610 *gripper_ = nullptr;

    // 手腕舵机(PWM 开环)
    Class_DS_Servo Wrist_Servo;
    // 上位机交互(帧注册/目标/反馈)
    SkyBlockInteract interact_;

    // 参数集合
    HardwareConfig Hardware = {};
    BigArmConfig BigArm = {};
    SmallArmConfig SmallArm = {};
    GripperConfig Gripper = {};
    GravityCompensationConfig Gravity = {};

    // 三轴运行时状态
    AxisState BigArm_State = {};
    AxisState SmallArm_State = {};
    AxisState Gripper_State = {};
    // 小臂运行阶段的速度环 kp, 找限位时临时替换为 SmallArm.Calibration_Speed_Kp
    float SmallArm_Speed_Kp_Running = 0.0f;
    bool Initialized = false;

    // 1ms 计算: 反馈 -> 找限位 -> 重力补偿 -> 下发目标
    void Calculate();
    // 更新三路电机反馈并换算成工程单位
    void Update_Feedback();
    // 大臂: 相对零点角度 -> mm
    void Update_BigArm_Feedback();
    // 小臂: 相对堵转点角度 + Stop_Angle -> 关节角
    void Update_SmallArm_Feedback();
    // 夹爪: 相对零点角度 -> mm
    void Update_Gripper_Feedback();
    // 大臂恒定前馈 + 小臂余弦前馈
    void Apply_Gravity_Compensation();
    // 三轴全程位置环, 下发目标角到电机
    void Calculate_Motors();
    // 找限位状态机, 返回值表示本拍是否完成
    bool Update_BigArm_Calibration();
    bool Update_SmallArm_Calibration();
    bool Update_Gripper_Calibration();
};

/**
 * @brief 三轴是否全部校准完成
 */
inline bool SkyBlock::Is_Calibrated() const
{
    return Is_BigArm_Calibrated() &&
           Is_SmallArm_Calibrated() &&
           Is_Gripper_Calibrated();
}

/**
 * @brief 获取大臂当前高度
 */
inline float SkyBlock::Get_BigArm_Position_Mm() const
{
    return BigArm_State.Current_Output;
}

/**
 * @brief 获取大臂当前速度
 */
inline float SkyBlock::Get_BigArm_Speed_Mmps() const
{
    return BigArm_State.Current_Speed_Output;
}

/**
 * @brief 获取大臂目标高度
 */
inline float SkyBlock::Get_BigArm_Target_Mm() const
{
    return BigArm_State.Target_Output;
}

/**
 * @brief 获取小臂当前角度
 */
inline float SkyBlock::Get_SmallArm_Angle_Deg() const
{
    return SmallArm_State.Current_Output * 180.0f / PI;
}

/**
 * @brief 获取小臂当前角速度
 */
inline float SkyBlock::Get_SmallArm_Speed_Degps() const
{
    return SmallArm_State.Current_Speed_Output * 180.0f / PI;
}

/**
 * @brief 获取小臂目标角度
 */
inline float SkyBlock::Get_SmallArm_Target_Deg() const
{
    return SmallArm_State.Target_Output * 180.0f / PI;
}

/**
 * @brief 获取夹爪当前位置
 */
inline float SkyBlock::Get_Gripper_Position_Mm() const
{
    return Gripper_State.Current_Output;
}

/**
 * @brief 获取夹爪当前速度
 */
inline float SkyBlock::Get_Gripper_Speed_Mmps() const
{
    return Gripper_State.Current_Speed_Output;
}

/**
 * @brief 获取夹爪目标位置
 */
inline float SkyBlock::Get_Gripper_Target_Mm() const
{
    return Gripper_State.Target_Output;
}

} // namespace Module

#endif
