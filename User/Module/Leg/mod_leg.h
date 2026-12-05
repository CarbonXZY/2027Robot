/**
* @file mod_leg.h
* @author lyh
* @date 2026-10-19
* @brief 腿控制: 4 个齿轮齿条, 前后两组各自同步
*
* 前左 + 前右为一组, 后左 + 后右为一组。
* 组内用交叉耦合强制同步, 两组之间相互独立, 各走各的虚拟主轴与目标。
* 目标与反馈均为腿的真实高度, 不是电机角度。
*/

#ifndef MOD_LEG_H
#define MOD_LEG_H

#include <array>
#include <cstdint>

#include "alg_cross_couple.h"
#include "alg_interpolator.h"
#include "dvc_motor_dji.h"

// #define ACTION_NEW      

namespace Module
{

/**
 * @brief 腿帧结构, id=3, 与上位机 R2_PC 的 leg_system 配对
 *
 * 上下行结构体名按「电机视角」命名: Tx = 下发给电机的指令, Rx = 电机回传的反馈。
 * 下行: 上位机 → 本板 [id=3][4×float 腿高(m)]           16B
 * 上行: 本板 → 上位机 [id=3][4×{velocity,position}]      32B
 *   velocity: 线速度 (m/s), position: 腿高 (m), 均向上为正
 */
#pragma pack(push, 1)
struct LegTx
{
    // 腿高 (m), 向上为正
    float position[4];
    
#ifdef ACTION_NEW
    float speed;
#endif
};

struct LegRx
{    
    Device::MotorFeedbackFrame motor[4];
    uint8_t front_completion_flag;
    uint8_t rear_completion_flag;
};
#pragma pack(pop)

/**
 * @brief 上位机链路的使能状态 (掉线保护)
 */
enum class LegStatus
{
    kDisable = 0,  // 失能: 不再接受新目标, 保持最后一帧目标
    kEnable,       // 使能: 跟随上位机下发的目标
};

class Leg
{
public:
    //

    // 固定 4 台电机, 顺序 lf, rf, lr, rr
    static constexpr uint32_t kMotorNum = 4;
    // 每组参与同步的电机数: 前组 lf+rf, 后组 lr+rr
    static constexpr uint32_t kGroupMotorNum = 2;

    // 状态枚举
    enum class Status
    {
        kInit,       // 上电后等待 4 台电机全部在线, 期间不输出
        kCalibrate,  // 主动向下找机械限位, 记录各电机零点
        kRunning,    // 正常跟踪目标高度
        kError,      // 故障锁存, 停止更新目标
    };

    // 前/后两组的腿高，单位 m
    struct Height
    {
        float front = 0.0f;
        float rear = 0.0f;
    };

    // 齿轮齿条机械参数, 下标与电机顺序一致
    struct Mechanical
    {
        float equivalent_radius[kMotorNum]; // 电机转角到齿条直线位移的等效半径 (m/rad)
        int8_t direction_sign[kMotorNum];
        // 前/后组各自允许的最大高度 (m)
        Height max_height = {0.4f, 0.4f};
    };

    // 主动找限位的参数
    struct Homing
    {
        float speed = 0.02f;            // 下降速度, m/s
        float speed_threshold = 0.002f; // 堵转速度阈值, m/s
        uint32_t debounce_ms = 150;     // 堵转消抖时间, ms
    };

    // struct State
    // {
    //     Status status = Status::kInit;
    //     Height now_height = {};
    //     bool enable = false;
    // };
    

    // 4 台电机的统一管理者, 顺序 lf, rf, lr, rr
    struct MotorGroup
    {
        Device::MotorDjiC620* lf = nullptr;
        Device::MotorDjiC620* rf = nullptr;
        Device::MotorDjiC620* lr = nullptr;
        Device::MotorDjiC620* rr = nullptr;

        // 按下标访问, 方便 4 电机循环; 顺序 lf, rf, lr, rr
        Device::MotorDjiC620* operator[](uint32_t index) const
        {
            switch (index)
            {
                case 0: return lf;
                case 1: return rf;
                case 2: return lr;
                case 3: return rr;
                default: return nullptr;
            }
        }
    };

    // 构造顺序为 lf, rf, lr, rr; 机械参数在构造时固定
    explicit Leg(const std::array<Device::MotorDjiC620*, kMotorNum>& motors,
        const Mechanical& mechanical);
    explicit Leg(const MotorGroup& motor_group, const Mechanical& mechanical);

    Leg() = delete;
    Leg& operator=(const Leg&) = delete;

    void Init(float average_speed, const Homing& homing,
        Algorithm::InterpolatorType interpolator_type = Algorithm::InterpolatorType::kPolynomial,
        float cross_couple_kp = 40);

    // 目标高度: 前组/后组各自独立, 也可同时设置
    void SetTargetFront(float target) { target_.front = target; new_target_flag_ = true; }
    void SetTargetRear(float target) { target_.rear = target; new_target_flag_ = true; }
    void SetTarget(float front, float rear)
    {
        target_.front = front;
        target_.rear = rear;
        new_target_flag_ = true;
    }
    void SetTarget(const Height& target) { target_ = target; new_target_flag_ = true; }

    void SetInterpolatorType(Algorithm::InterpolatorType type) { interpolator_type_ = type; }
    void SetAverageSpeed(float speed) { average_speed_ = speed; }
    void SetCrossCouple(bool enable) { cross_couple_enable_ = enable; }
    // 前/后两组刚度可分别整定
    void SetCrossCoupleKp(float kp)
    {
        cross_couple_front_.SetKp(kp);
        cross_couple_rear_.SetKp(kp);
    }
    void SetFrontCrossCoupleKp(float kp) { cross_couple_front_.SetKp(kp); }
    void SetRearCrossCoupleKp(float kp) { cross_couple_rear_.SetKp(kp); }
    void SetGravityComp(float current, uint32_t idx) { gravity_comp[idx] = current; }
    void SetGravityComp(const std::array<float, kMotorNum>& current);

    // 重力补偿读取
    float GetGravityComp(uint32_t idx) const { return gravity_comp[idx]; }
    const std::array<float, kMotorNum>& GetGravityComp() const { return gravity_comp; }

    Status GetStatus() const { return status_; }
    void SetHoming(const Homing& homing) { homing_ = homing; }
    const Homing& GetHoming() const { return homing_; }

    float GetTargetFront() const { return target_.front; }
    float GetTargetRear() const { return target_.rear; }
    const Height& GetTarget() const { return target_; }
    // 当前腿高 (前/后组平均高度)
    const Height& GetHeight() const { return now_height_; }
    const Mechanical& GetMechanical() const { return mechanical_; }
    bool GetCrossCoupleEnable() const { return cross_couple_enable_; }
    bool GetMotorAllEnabled() const;

    bool IsMasterAxisDone() const;
    bool IsFrontMasterAxisDone() const;
    bool IsRearMasterAxisDone() const;

    // 和 Chassis 相同的一拍入口
    void TimCalculatePeriodElapsedCallback();
    void Tim100msAlivePeriodElapsedCallback();

    // // 通信缓冲: 通信中间件直接读写
    // // 下行: 上位机下发的关节目标位置
    // LegTx tx_buffer_{};
    // // 上行: 回传给上位机的电机反馈
    // LegRx rx_buffer_{};

protected:
    //

    // 4 台电机统一由 MotorGroup 管理
    MotorGroup motor_group_;
    // 电机编码器偏移量, 下标 lf, rf, lr, rr (已改用 ZeroEncoder, 保留备查)
    // float offset_[kMotorNum] = {};
    // 校准完成（下限位）时对应的高度值, 必须非正; 进入 kRunning 时零点按此平移
    float initial_height_ = -0.02f;
    // 电机电流重力补偿, 下标 lf, rf, lr, rr
    std::array<float, kMotorNum> gravity_comp = {};

    // 前组虚拟主轴插值规划器
    Algorithm::InterpolatorTime<double> front_master_axis_;
    // 后组虚拟主轴插值规划器
    Algorithm::InterpolatorTime<double> rear_master_axis_;
    // 插值规划器插值类型
    Algorithm::InterpolatorType interpolator_type_ = Algorithm::InterpolatorType::kPolynomial;

    // 交叉耦合: 两组互相独立, 各自只在组内求平均与补偿
    Algorithm::CrossCouple<kGroupMotorNum> cross_couple_front_;
    Algorithm::CrossCouple<kGroupMotorNum> cross_couple_rear_;

    // 运行时点到点的平均速度 (单位: m/s)
    float average_speed_ = 0.1f;

    // 机械参数
    Mechanical mechanical_;

    // 目标高度(前/后组独立) 与上一次目标高度
    Height target_, prev_target_;
    // 当前腿高(前/后组独立), 由组内电机位置换算并取平均得到
    Height now_height_;
    // debug: 为了调试方便一次性设置多个值
    bool new_target_flag_ = false;

    // 实际给 4 台电机的输出量
    struct
    {
        float speed_kff[kMotorNum] = {};
        float position_real[kMotorNum] = {};
    } output_;

    // 状态机
    Status status_ = Status::kInit;
    // 各自的位置
    float leg_height_[4] = {};
    // 主动找限位参数
    Homing homing_ = {};
    // 各电机是否已完成找限位
    bool homing_done_[kMotorNum] = {};
    // 交叉耦合控制开关
    bool cross_couple_enable_ = true;

    // 记录真正的时间
    uint32_t prev_time_us_ = 0;
    uint32_t delta_time_us_ = 1;

    void LimitOutput();

    void FiniteStateMachine();
    void EnterCalibrate();
    void EnterRunning();
    void EnterError();

    bool HomingStep();
    void RunningStep();
    void ErrorStep();
    void ResetMotion();

    void ParamValidation();
    void UpdateData();
    void NewTargetHandler();
    void CalculateOutput();
    void OutputToMotor();
};

class LegInteract : public Leg
{
public:
    //
    
    using Leg::Leg;

    LegInteract() = delete;
    LegInteract& operator=(const LegInteract&) = delete;

    void Init(float average_speed, const Homing& homing,
        Algorithm::InterpolatorType interpolator_type = Algorithm::InterpolatorType::kPolynomial,
        float cross_couple_kp = 40);

    // 上位机掉线保护: 失能后保持最后一帧目标, 不再接受新指令
    void SetState(LegStatus status) { enable_status_ = status; }

    void TimCalculatePeriodElapsedCallback();

protected:
    //
    

    // 通信缓冲: 通信中间件直接读写
    // 下行: 上位机下发的关节目标位置
    LegTx tx_buffer_{};
    // 上行: 回传给上位机的电机反馈
    LegRx rx_buffer_{};
    // 上位机链路使能状态
    LegStatus enable_status_ = LegStatus::kDisable;

    void UsbRegister();
    void UsbSetTarget();
    void UsbFeedback();


};

/**
 * @brief 腿控制(EMA 目标跟踪版本): 4 个齿轮齿条, 前后两组各自同步
 *
 * 与 Leg 并列的另一套实现: 目标不预切成固定步数轨迹, 而是每组一个状态递推跟踪器,
 * 目标先过 EMA 平滑, 再由受速度上限与加速度上限约束的状态去追,
 * 速度前馈直接取跟踪器速度状态, 不做相邻差分。
 * 机械参数、限位参数、电机组与状态枚举直接复用 Leg 的定义, 配置常量两边通用。
 */
class LegWithEma
{
public:
    //

    // 与 Leg 共用同一套配置类型, 便于用同一份参数实例化两套实现
    using Status = Leg::Status;
    using Height = Leg::Height;
    using Mechanical = Leg::Mechanical;
    using Homing = Leg::Homing;
    using MotorGroup = Leg::MotorGroup;

    // 固定 4 台电机, 顺序 lf, rf, lr, rr
    static constexpr uint32_t kMotorNum = Leg::kMotorNum;
    // 每组参与同步的电机数: 前组 lf+rf, 后组 lr+rr
    static constexpr uint32_t kGroupMotorNum = Leg::kGroupMotorNum;

    // 构造顺序为 lf, rf, lr, rr; 机械参数在构造时固定
    explicit LegWithEma(const std::array<Device::MotorDjiC620*, Leg::kMotorNum>& motors,
        const Mechanical& mechanical);
    explicit LegWithEma(const MotorGroup& motor_group, const Mechanical& mechanical);

    LegWithEma() = delete;
    LegWithEma& operator=(const LegWithEma&) = delete;

    void Init(float average_speed, const Homing& homing, float cross_couple_kp = 40);

    // 目标高度: 前组/后组各自独立, 也可同时设置
    void SetTargetFront(float target) { target_.front = target; }
    void SetTargetRear(float target) { target_.rear = target; }
    void SetTarget(float front, float rear)
    {
        target_.front = front;
        target_.rear = rear;
    }
    void SetTarget(const Height& target) { target_ = target; }

    void SetAverageSpeed(float speed) { average_speed_ = speed; }
    // 设定 EMA 时间常数 (s), 越大越平滑
    void SetEmaTimeConstant(float tau) { ema_tau_ = tau; }
    // 设定加速度上限 (m/s^2)
    void SetMaxAcceleration(float acceleration) { max_acceleration_ = acceleration; }
    void SetCrossCouple(bool enable) { cross_couple_enable_ = enable; }
    // 前/后两组刚度可分别整定
    void SetCrossCoupleKp(float kp)
    {
        cross_couple_front_.SetKp(kp);
        cross_couple_rear_.SetKp(kp);
    }
    void SetFrontCrossCoupleKp(float kp) { cross_couple_front_.SetKp(kp); }
    void SetRearCrossCoupleKp(float kp) { cross_couple_rear_.SetKp(kp); }
    void SetGravityComp(float current, uint32_t idx) { gravity_comp[idx] = current; }
    void SetGravityComp(const std::array<float, kMotorNum>& current);

    // 重力补偿读取
    float GetGravityComp(uint32_t idx) const { return gravity_comp[idx]; }
    const std::array<float, kMotorNum>& GetGravityComp() const { return gravity_comp; }

    Status GetStatus() const { return status_; }
    void SetHoming(const Homing& homing) { homing_ = homing; }
    const Homing& GetHoming() const { return homing_; }

    float GetTargetFront() const { return target_.front; }
    float GetTargetRear() const { return target_.rear; }
    const Height& GetTarget() const { return target_; }
    // 当前腿高 (前/后组平均高度)
    const Height& GetHeight() const { return now_height_; }
    const Mechanical& GetMechanical() const { return mechanical_; }
    bool GetCrossCoupleEnable() const { return cross_couple_enable_; }
    bool GetMotorAllEnabled() const;

    bool IsMasterAxisDone() const;
    bool IsFrontMasterAxisDone() const;
    bool IsRearMasterAxisDone() const;

    // 和 Chassis 相同的一拍入口
    void TimCalculatePeriodElapsedCallback();
    void Tim100msAlivePeriodElapsedCallback();

protected:
    //

    // 4 台电机统一由 MotorGroup 管理
    MotorGroup motor_group_;
    // 电机编码器偏移量, 下标 lf, rf, lr, rr (已改用 ZeroEncoder, 保留备查)
    // float offset_[kMotorNum] = {};
    // 校准完成（下限位）时对应的高度值, 必须非正; 进入 kRunning 时零点按此平移
    float initial_height_ = -0.02f;
    // 电机电流重力补偿, 下标 lf, rf, lr, rr
    std::array<float, kMotorNum> gravity_comp = {};

    // 目标跟踪器状态 (位置 m, 速度 m/s)
    struct Tracker
    {
        // EMA 平滑后的目标
        float smoothed_target = 0.0f;
        // 参考位置
        float position = 0.0f;
        // 参考速度
        float speed = 0.0f;
        // 最近一次目标
        float target = 0.0f;
    };

    // 前组目标跟踪器
    Tracker front_tracker_;
    // 后组目标跟踪器
    Tracker rear_tracker_;

    // 交叉耦合: 两组互相独立, 各自只在组内求平均与补偿
    Algorithm::CrossCouple<kGroupMotorNum> cross_couple_front_;
    Algorithm::CrossCouple<kGroupMotorNum> cross_couple_rear_;

    // 点到点速度上限 (m/s)
    float average_speed_ = 0.1f;
    // EMA 时间常数 (s)
    float ema_tau_ = 0.15f;
    // 加速度上限 (m/s^2)
    float max_acceleration_ = 0.5f;

    // 机械参数
    Mechanical mechanical_;

    // 目标高度(前/后组独立)
    Height target_;
    // 当前腿高(前/后组独立), 由组内电机位置换算并取平均得到
    Height now_height_;

    // 实际给 4 台电机的输出量
    struct
    {
        float speed_kff[kMotorNum] = {};
        float position_real[kMotorNum] = {};
    } output_;

    // 状态机
    Status status_ = Status::kInit;
    // 各自的位置
    float leg_height_[4] = {};
    // 主动找限位参数
    Homing homing_ = {};
    // 各电机是否已完成找限位
    bool homing_done_[kMotorNum] = {};
    // 交叉耦合控制开关
    bool cross_couple_enable_ = true;

    // 记录真正的时间
    uint32_t prev_time_us_ = 0;
    uint32_t delta_time_us_ = 1;

    // 跟踪器: 复位到指定位置
    void ResetTracker(Tracker& tracker, float position);
    // 跟踪器: 按真实经过时间递推一拍
    void UpdateTracker(Tracker& tracker, float target, float dt);
    // 跟踪器是否已吸附到最近一次目标 (递推内吸附与到位判定共用)
    bool IsTrackerSettled(const Tracker& tracker) const;

    void LimitOutput();

    void FiniteStateMachine();
    void EnterCalibrate();
    void EnterRunning();
    void EnterError();

    bool HomingStep();
    void RunningStep();
    void ErrorStep();
    void ResetMotion();

    void ParamValidation();
    void UpdateData();
    void CalculateOutput();
    void OutputToMotor();
};

class LegWithEmaInteract : public LegWithEma
{
public:
    //

    using LegWithEma::LegWithEma;

    LegWithEmaInteract() = delete;
    LegWithEmaInteract& operator=(const LegWithEmaInteract&) = delete;

    void Init(float average_speed, const Homing& homing, float cross_couple_kp = 40);

    // 上位机掉线保护: 失能后保持最后一帧目标, 不再接受新指令
    void SetState(LegStatus status) { enable_status_ = status; }

    void TimCalculatePeriodElapsedCallback();

protected:
    //

    // 通信缓冲: 通信中间件直接读写
    // 下行: 上位机下发的关节目标位置
    LegTx tx_buffer_{};
    // 上行: 回传给上位机的电机反馈
    LegRx rx_buffer_{};
    // 上位机链路使能状态
    LegStatus enable_status_ = LegStatus::kDisable;

    void UsbRegister();
    void UsbSetTarget();
    void UsbFeedback();
};

/**
 * @brief 腿控(纯位置环版本): 4 个齿轮齿条, 前后两组各自同步
 *
 * 没有规划器: 目标高度每拍直接换算成电机转角, 交给电机自己的位置环跟踪,
 * 目标可随时打断并立即生效, 代价是阶跃冲击.
 * 高度<->转角换算、状态机、找限位、零点平移、重力补偿与 Leg 相同.
 * 交叉耦合保留但默认 kp = 0, 不启用.
 */
class LegPurePid
{
public:
    //

    // 与 Leg 共用同一套配置类型
    using Status = Leg::Status;
    using Height = Leg::Height;
    using Mechanical = Leg::Mechanical;
    using Homing = Leg::Homing;
    using MotorGroup = Leg::MotorGroup;
    // 电机运行参数
    using MotorParameters = Device::MotorDjiC620::Parameters;

    // 固定 4 台电机, 顺序 lf, rf, lr, rr
    static constexpr uint32_t kMotorNum = Leg::kMotorNum;
    // 每组参与同步的电机数: 前组 lf+rf, 后组 lr+rr
    static constexpr uint32_t kGroupMotorNum = Leg::kGroupMotorNum;

    // 构造顺序为 lf, rf, lr, rr; 机械参数在构造时固定
    explicit LegPurePid(const std::array<Device::MotorDjiC620*, Leg::kMotorNum>& motors,
        const Mechanical& mechanical);
    explicit LegPurePid(const MotorGroup& motor_group, const Mechanical& mechanical);

    LegPurePid() = delete;
    LegPurePid& operator=(const LegPurePid&) = delete;

    // max_speed 为位置环输出对应的最大高度速度 (m/s)
    // running_params 下标顺序 lf, rf, lr, rr
    void Init(float max_speed, const Homing& homing,
        const std::array<MotorParameters, Leg::kMotorNum>& running_params,
        float cross_couple_kp = 0.0f);

    // 目标高度: 前组/后组各自独立, 也可同时设置
    void SetTargetFront(float target) { target_.front = target; }
    void SetTargetRear(float target) { target_.rear = target; }
    void SetTarget(float front, float rear)
    {
        target_.front = front;
        target_.rear = rear;
    }
    void SetTarget(const Height& target) { target_ = target; }

    // 设定最大速度 (m/s), 用于位置环输出限幅
    void SetMaxSpeed(float speed) { max_speed_ = speed; }
    void SetCrossCouple(bool enable) { cross_couple_enable_ = enable; }
    // 前/后两组刚度可分别整定
    void SetCrossCoupleKp(float kp)
    {
        cross_couple_front_.SetKp(kp);
        cross_couple_rear_.SetKp(kp);
    }
    void SetFrontCrossCoupleKp(float kp) { cross_couple_front_.SetKp(kp); }
    void SetRearCrossCoupleKp(float kp) { cross_couple_rear_.SetKp(kp); }
    void SetGravityComp(float current, uint32_t idx) { gravity_comp[idx] = current; }
    void SetGravityComp(const std::array<float, kMotorNum>& current);

    // 重力补偿读取
    float GetGravityComp(uint32_t idx) const { return gravity_comp[idx]; }
    const std::array<float, kMotorNum>& GetGravityComp() const { return gravity_comp; }

    Status GetStatus() const { return status_; }
    void SetHoming(const Homing& homing) { homing_ = homing; }
    const Homing& GetHoming() const { return homing_; }

    float GetTargetFront() const { return target_.front; }
    float GetTargetRear() const { return target_.rear; }
    const Height& GetTarget() const { return target_; }
    // 当前腿高 (前/后组平均高度)
    const Height& GetHeight() const { return now_height_; }
    const Mechanical& GetMechanical() const { return mechanical_; }
    bool GetCrossCoupleEnable() const { return cross_couple_enable_; }
    bool GetMotorAllEnabled() const;

    bool IsMasterAxisDone() const;
    bool IsFrontMasterAxisDone() const;
    bool IsRearMasterAxisDone() const;

    // 和 Chassis 相同的一拍入口
    void TimCalculatePeriodElapsedCallback();
    void Tim100msAlivePeriodElapsedCallback();

protected:
    //

    // 4 台电机统一由 MotorGroup 管理
    MotorGroup motor_group_;
    // 电机编码器偏移量, 下标 lf, rf, lr, rr (已改用 ZeroEncoder, 保留备查)
    // float offset_[kMotorNum] = {};
    // 校准完成（下限位）时对应的高度值, 必须非正; 进入 kRunning 时零点按此平移
    float initial_height_ = -0.015f;
    // 电机电流重力补偿, 下标 lf, rf, lr, rr
    std::array<float, kMotorNum> gravity_comp = {};

    // 交叉耦合: 两组互相独立, 各自只在组内求平均与补偿; 默认 kp = 0, 预留
    Algorithm::CrossCouple<kGroupMotorNum> cross_couple_front_;
    Algorithm::CrossCouple<kGroupMotorNum> cross_couple_rear_;

    // 位置环输出对应的最大高度速度 (m/s)
    float max_speed_ = 0.2f;
    // 各台电机的运行参数, 下标 lf, rf, lr, rr
    std::array<MotorParameters, kMotorNum> running_params_ = {};

    // 机械参数
    Mechanical mechanical_;

    // 目标高度(前/后组独立)
    Height target_;
    // 当前腿高(前/后组独立), 由组内电机位置换算并取平均得到
    Height now_height_;
    // 当前高度速度(前/后组独立), 由组内电机转速换算并取平均得到 (m/s)
    Height now_speed_;

    // 实际给 4 台电机的输出量
    struct
    {
        float speed_kff[kMotorNum] = {};
        float position_real[kMotorNum] = {};
    } output_;

    // 状态机
    Status status_ = Status::kInit;
    // 各自的位置
    float leg_height_[4] = {};
    // 主动找限位参数
    Homing homing_ = {};
    // 各电机是否已完成找限位
    bool homing_done_[kMotorNum] = {};
    // 交叉耦合控制开关
    bool cross_couple_enable_ = true;

    void FiniteStateMachine();
    void EnterCalibrate();
    void EnterRunning();
    void EnterError();

    bool HomingStep();
    void RunningStep();
    void ErrorStep();
    void ResetMotion();

    void LimitOutput();

    void ParamValidation();
    void UpdateData();
    void CalculateOutput();
    void OutputToMotor();
};

class LegPurePidInteract : public LegPurePid
{
public:
    //

    using LegPurePid::LegPurePid;

    LegPurePidInteract() = delete;
    LegPurePidInteract& operator=(const LegPurePidInteract&) = delete;

    void Init(float max_speed, const Homing& homing,
        const std::array<MotorParameters, Leg::kMotorNum>& running_params,
        float cross_couple_kp = 0.0f);

    // 上位机掉线保护: 失能后保持最后一帧目标, 不再接受新指令
    void SetState(LegStatus status) { enable_status_ = status; }

    void TimCalculatePeriodElapsedCallback();

protected:
    //

    // 通信缓冲: 通信中间件直接读写
    // 下行: 上位机下发的关节目标位置
    LegTx tx_buffer_{};
    // 上行: 回传给上位机的电机反馈
    LegRx rx_buffer_{};
    // 上位机链路使能状态
    LegStatus enable_status_ = LegStatus::kDisable;

    void UsbRegister();
    void UsbSetTarget();
    void UsbFeedback();
};

} // namespace Module


#endif
