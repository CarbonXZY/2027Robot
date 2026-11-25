/**
* @file mod_sky.h
* @author lyh
* @date 2026-10-26
* @brief BR 夹取天空方块: 二连杆臂 + 腕部差动 pitch/yaw
*
* 机构组成：
* 二连杆臂 + yaw旋转末端
*
* 电机定义： elbow(C620), wrist_l(C610), wrist_r(C610)
* 关节定义： elbow, pitch, yaw
*
* 角度约定：
*   elbow_global : 大臂相对水平方向的角度, 0 = 水平, 向上为正
*   pitch_global : 前臂相对水平方向的绝对角度, 向上为正
*   pitch_local  : 前臂与大臂延长线的夹角(腕部关节角), 向上为正
*                  pitch_global = elbow_global + pitch_local
*   yaw_relative : 末端绕前臂轴的相对转角, 零点为找零姿态, 不做归一化
*
* 映射关系：
*   R_i 为 Mechanical 中带符号的减速比 (电机输出轴 rad / 关节 rad)
*   q_i = (θ_i - offset_i) / R_i
*   正解： elbow        = q_e
*          pitch_local = q_l + q_r
*          pitch_global= elbow + pitch_local
*          yaw_relative= q_l - q_r
*   逆解： pitch_local = pitch_global - elbow
*          q_l = (pitch_local + yaw_relative) / 2
*          q_r = (pitch_local - yaw_relative) / 2
*          θ_i = offset_i + R_i * q_i
*
* 找零：
*   elbow 有独立硬限位, 单独找零;
*   腕部两台同向驱动, 顶 pitch 下限位, 任一堵转则两台同时停;
*   yaw 无限位且只要求相对量, 不单独找零。
*/
#ifndef MOD_SKY_H
#define MOD_SKY_H

#include <cstdint>

#include "dvc_motor_dji.h"
#include "drv_math.h"

namespace Module
{
//

/**
 * 下行帧
 */
struct SkyTx
{

};

/**
 * @brief BR 夹取天空方块
 */
class Sky
{
public:
    //

    static constexpr uint32_t kMotorNum = 3;

    // 状态枚举
    enum class Status
    {
        kInit,       // 上电后等待 3 台电机全部在线, 期间不输出
        kCalibrate,  // elbow 独立找限位, 腕部整组找 pitch 下限位
        kRunning,    // 正常跟踪关节目标
        kError,      // 故障锁存, 保持当前位置
    };

    /**
     * @brief 三个电机的机械参数
     * 带符号的减速比: 电机输出轴 rad / 关节 rad, 负号表示反向
     *
     * 设备层的 gearbox_rate 已在电机构造时除过, 这里只表示额外的传动比;
     * 若电机构造参数已给对, 填 +1 / -1 即可。
     */
    struct Mechanical
    {
        float elbow = 1.0f;
        float wrist_l = 1.0f;
        float wrist_r = 1.0f;
    };

    struct Joint
    {
        float elbow_global = 0.0f;  // elbow 绝对朝向弧度, 0 = 水平, 向上为正
        float pitch_global = 0.0f;  // pitch 绝对朝向弧度, 向上为正
        float yaw_relative = 0.0f;  // yaw   相对转动弧度, 零点为找零姿态
    };

    // 关节限位
    struct Limit
    {
        float min = 0.0f;
        float max = 0.0f;
    };

    /**
     * @brief 找零参数, 以关节角速度表达
     * 符号决定方向, 电机侧的速度由带符号减速比自动换算
     */
    struct Homing
    {
        float elbow_speed = -0.1f;            // elbow 关节角速度 (rad/s)
        float elbow_speed_threshold = 0.02f;  // elbow 堵转判据 (rad/s)
        float pitch_speed = -0.5f;            // pitch 关节角速度 (rad/s), 两台腕电机同向驱动
        float pitch_speed_threshold = 0.02f;  // pitch 堵转判据 (rad/s)
        uint32_t debounce_ms = 100;           // 堵转消抖时间 (ms)
    };

    struct MotorGroup
    {
        Device::MotorDjiC620 *motor_elbow;
        Device::MotorDjiC610 *motor_wrist_l;
        Device::MotorDjiC610 *motor_wrist_r;
    };


    explicit Sky(const MotorGroup& motor_group,
                 const Mechanical& mechanical);

    Sky() = delete;
    Sky& operator=(const Sky&) = delete;

    // 初始化, 进入 kInit; 不做电机操作, 等电机全部在线后自行进入找零
    void Init();
    void Init(const Homing& homing);

    void SetTarget(const Joint& target) { target_ = target; }
    void SetTarget(float elbow, float pitch, float yaw)
    {
        target_.elbow_global = elbow;
        target_.pitch_global = pitch;
        target_.yaw_relative = yaw;
    }
    void SetTargetElbow(float elbow) { target_.elbow_global = elbow; }
    void SetTargetPitch(float pitch) { target_.pitch_global = pitch; }
    void SetTargetYaw(float yaw) { target_.yaw_relative = yaw; }

    // 位置环输出(即速度目标)上限, 关节角速度 (rad/s)
    void SetSpeedMax(const Joint& speed_max) { speed_max_ = speed_max; }
    // 关节限位: 0 = elbow_global, 1 = wrist_l 关节角 q_l, 2 = wrist_r 关节角 q_r
    // 与 GetNow()/SetTarget() 同一坐标系, 不做平移
    void SetLimit(uint32_t index, float min, float max);
    // yaw 线缆限位, 单独约束 yaw_relative
    void SetYawLimit(float min, float max);
    // 找零姿态对应的关节角, 进入 kRunning 时用于平移零点
    void SetInitialAngle(const Joint& initial_angle) { initial_angle_ = initial_angle; }
    // 重力补偿增益: 0 = elbow, 1 = pitch
    void SetGravityKff(uint32_t index, float kff);
    float GetGravityKff(uint32_t index) const;
    const Limit& GetLimit(uint32_t index) const;
    const Limit& GetYawLimit() const { return yaw_limit_; }

    const Joint& GetTarget() const { return target_; }
    const Joint& GetNow() const { return now_; }
    const Joint& GetInitialAngle() const { return initial_angle_; }
    const Mechanical& GetMechanical() const { return mechanical_; }
    Status GetStatus() const { return status_; }
    bool IsHomingDone() const;
    bool GetMotorAllEnabled() const;

    // 和 Chassis / Leg 相同的一拍入口
    void TimCalculatePeriodElapsedCallback();
    void Tim100msAlivePeriodElapsedCallback();

protected:
    //

    MotorGroup motor_group_;
    Mechanical mechanical_;
    // 电机编码器偏移量, 下标 elbow, wrist_l, wrist_r
    float offset_[kMotorNum] = {};

    // elbow 和 pitch 的重力补偿增益，yaw 不需要
    float gravity_kff_[kMotorNum-1] = {};
    // 实际下发到三台电机的重力前馈电流
    float gravity_current_[kMotorNum] = {};

    Joint target_ = {};
    Joint now_ = {};
    // 找零姿态对应的关节角 (与 Joint 同语义)
    Joint initial_angle_ = {
        .elbow_global = 0,
        .pitch_global = -PI/2,
        .yaw_relative = 0
    };
    // 逆解得到的三个电机位置目标, 下标 elbow, wrist_l, wrist_r
    float target_motor_angle_[kMotorNum] = {};

    // 关节角速度上限 (rad/s)
    Joint speed_max_ = {
        .elbow_global = 2.0f,
        .pitch_global = 2.0f,
        .yaw_relative = 2.0f
    };

    // 关节限位: 0 = elbow_global, 1 = wrist_l 关节角 q_l, 2 = wrist_r 关节角 q_r
    Limit limit_[kMotorNum] = {
        {.min = -PI/2, .max = PI},
        {.min = -PI/3, .max = PI/3},
        {.min = -PI, .max = PI},
    };
    // yaw 线缆限位, 约束 yaw_relative
    Limit yaw_limit_ = {.min = -PI, .max = PI};

    // 找零参数
    Homing homing_ = {};
    // 各电机是否已完成找零
    bool homing_done_[kMotorNum] = {};

    Status status_ = Status::kInit;

    // 状态机
    void FiniteStateMachine();
    void EnterCalibrate();
    void EnterRunning();
    void EnterError();

    bool HomingStep();
    void RunningStep();
    void ErrorStep();

    void ParamValidation();
    void UpdateData();
    void CalculateGravityComp();
    void CalculateOutput();
    void LimitOutput();
    void OutputToMotor();

    // 正逆解, 只在这两个函数里出现减速比与差动关系
    void MotorToJoint(const float* motor_angle, Joint& joint) const;
    void JointToMotor(const Joint& joint, float* motor_angle) const;

    // 三台电机类型不同, 用这些函数抹平差异
    void InitMotor(uint32_t index, Device::MotorControlMethod method, bool running);
    void CalculateMotor(uint32_t index);
    void SetTargetPosition(uint32_t index, float position);
    void SetFeedforwardOmega(uint32_t index, float omega);
    void SetFeedforwardCurrent(uint32_t index, float current);
    void SetPositionOutMax(uint32_t index, float out_max);
    float GetNowAngle(uint32_t index) const;
    bool IsMotorEnabled(uint32_t index) const;
    bool CalibrateMotor(uint32_t index, const Device::CalibrateParams& params, float& offset);
    void MotorAlive100ms(uint32_t index);
};

} // namespace Module


#endif
