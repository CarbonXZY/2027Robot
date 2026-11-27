/**
 * @file    sky_block_system.hpp
 * @author  lyh
 * @date    2026-11-27
 * @brief   天空方块机构：大臂、小臂、腕部舵机、夹爪四轴
 *
 * 与下位机 id=4 帧逐字节对应：
 *   下行 PC -> MCU：SkyBlockTx 16B = 大臂目标(mm) + 小臂目标(deg) + 腕目标(0~1) + 夹爪目标(mm)
 *   上行 MCU -> PC：SkyBlockRx 24B = 大臂/小臂/夹爪三路 MotorFeedbackFrame
 *
 * 分两层：
 * - SkyBlockSystem：SystemInterface，只做通信帧与 4 个 joint 接口之间的搬运。
 * - SkyBlockController：ControllerInterface，认领 4 个 joint 的接口，内部跑 SkyBlockFsm。
 *
 * 接口数值沿用固件原生单位（mm / deg / 归一化）。URDF 的 joint 类型与限位只是建模
 * 元数据，ros2_control 与 joint_state_broadcaster 不做单位换算；若后续需要可视化或
 * 接 MoveIt，应在硬件层额外增加到 SI 单位的换算。
 */

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <sky_block_msgs/action/command.hpp>

#include "alg_fsm.h"
#include "Communication_Interface.hpp"
#include "motor_base.hpp"

namespace sky_block
{

/// 四个控制轴
constexpr size_t kAxisCount = 4u;

/// 各轴在接口数组中的固定顺序，export_* 与 controller 认领都按这个顺序
enum AxisIndex : size_t
{
    kBigArm = 0,    ///< 大臂：直线伸缩/升降，单位 mm
    kSmallArm = 1,  ///< 小臂：旋转关节，单位 deg
    kWrist = 2,     ///< 腕部：DS 舵机，归一化 0~1
    kGripper = 3,   ///< 夹爪：开合，单位 mm
};

#pragma pack(push, 1)
/**
 * @brief 天空方块下发结构体（PC -> MCU，16B）
 *
 * 各字段的物理限幅由下位机再做一次，PC 侧写之前也会先夹紧，避免异常值上线。
 */
struct SkyBlockTx
{
    float big_arm_target_mm;     ///< 大臂目标位置，0~390mm
    float small_arm_target_deg;  ///< 小臂目标角度，-60~150deg，0 为水平
    float wrist_target;          ///< 腕部目标，归一化 0~1
    float gripper_target_mm;     ///< 夹爪目标位置，0~60mm
};

/**
 * @brief 天空方块回传结构体（MCU -> PC，24B）
 *
 * 腕部舵机没有反馈，所以这里只有三路电机反馈。
 */
struct SkyBlockRx
{
    Device::MotorFeedbackFrame big_arm;    ///< 大臂：velocity mm/s，position mm
    Device::MotorFeedbackFrame small_arm;  ///< 小臂：velocity deg/s，position deg
    Device::MotorFeedbackFrame gripper;    ///< 夹爪：velocity mm/s，position mm
};
#pragma pack(pop)

static_assert(sizeof(Device::MotorFeedbackFrame) == 8, "MotorFeedbackFrame 必须是两个 float");
static_assert(sizeof(SkyBlockTx) == 16, "SkyBlockTx 必须与固件 16B 一致");
static_assert(sizeof(SkyBlockRx) == 24, "SkyBlockRx 必须与固件 24B 一致");

/**
 * @brief 天空方块硬件层（ros2_control SystemInterface）
 *
 * 收发交给 shared_package 的 CommunicationInterface：整个结构体绑成一帧，
 * 本类的 read/write 只读写 tx_buffer_ / rx_buffer_ 两个结构体。
 *
 * URDF 声明 4 个 joint，本类按名称映射后按固定顺序借出接口：
 *   command: 大臂/小臂/腕/夹爪 各一个 position
 *   state:   大臂/小臂/腕/夹爪 各一个 position，另加大臂/小臂/腕/夹爪的 velocity
 */
class SkyBlockSystem : public hardware_interface::SystemInterface
{
public:
    CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    /// URDF 里 4 个 joint 的名字，按 AxisIndex 存放
    std::array<std::string, kAxisCount> joint_names_{};

    /// 命令接口后备存储，按 AxisIndex 存放
    std::array<double, kAxisCount> target_{};

    /// 状态接口后备存储，按 AxisIndex 存放
    std::array<double, kAxisCount> now_position_{};
    std::array<double, kAxisCount> now_velocity_{};

    /// 绑定到 CommunicationInterface 的两个结构体：发 / 收
    SkyBlockTx tx_buffer_{};
    SkyBlockRx rx_buffer_{};

    /// 指向全局实例 g_usb_communication_interface
    Middleware::CommunicationInterface * communication_interface_ = nullptr;
};

/**
 * @brief 天空方块状态机的内部状态
 *
 * 每个状态对应一组四轴目标；动作由若干状态串联而成。
 */
enum class SkyBlockStatus : uint8_t
{
    kInit = 0,       ///< 收纳/安全位
    kPickApproach,   ///< 取块：移动到抓取姿态，夹爪张开
    kPickClose,      ///< 取块：夹爪夹紧
    kPickLift,       ///< 取块：抬离，动作完成后停在这里（持有中）
    kPlaceApproach,  ///< 放块：移动到放置姿态，保持夹紧
    kPlaceOpen,      ///< 放块：夹爪松开
    kPlaceRetract,   ///< 放块：抬离，动作完成后停在这里（空手）
    kCount
};

/**
 * @brief 动作里的动作，取值与 sky_block_msgs/action/Command 的常量一致
 */
enum class SkyBlockAction : uint8_t
{
    kPickup = 0,
    kPlace = 1,
    kHome = 2,
    kCount
};

class SkyBlockController;

/**
 * @brief 天空方块状态机
 *
 * 只在控制器 update() 的实时线程里跑；Action 回调线程只写 atomic 请求。
 */
class SkyBlockFsm : public Algorithm::Fsm
{
public:
    SkyBlockController * controller_ = nullptr;

    void TimStatusPeriodElapsedCallback();
};

/**
 * @brief 天空方块控制器（自定义 ros2_control 控制器）
 *
 * 认领 4 个 joint 的 position 命令接口与 position/velocity 状态接口，
 * 每拍按状态机当前状态把四轴目标刷进命令接口，并判断是否到位。
 */
class SkyBlockController : public controller_interface::ControllerInterface
{
public:
    ~SkyBlockController() override;

    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    friend class SkyBlockFsm;

private:
    /// 状态数量，三个目标数组都按它分配
    static constexpr size_t kStatusCount = static_cast<size_t>(SkyBlockStatus::kCount);

    // ------------------------------------------------------------------
    // 各状态的四轴目标。全部为占位值，需实机示教后回填。
    // 大臂/小臂目标故意全为非 0：标定完成前下位机反馈恒为 0，目标为 0 会被误判到位。
    // ------------------------------------------------------------------
    const double big_arm_target_[kStatusCount] = {
        30.0,   // kInit          待示教，mm
        120.0,  // kPickApproach  待示教，mm
        120.0,  // kPickClose     待示教，mm
        260.0,  // kPickLift      待示教，mm
        180.0,  // kPlaceApproach 待示教，mm
        180.0,  // kPlaceOpen     待示教，mm
        260.0,  // kPlaceRetract  待示教，mm
    };
    const double small_arm_target_[kStatusCount] = {
        10.0,   // kInit          待示教，deg（故意非 0，规避下位机目标死区）
        40.0,   // kPickApproach  待示教，deg
        40.0,   // kPickClose     待示教，deg
        70.0,   // kPickLift      待示教，deg
        -20.0,  // kPlaceApproach 待示教，deg
        -20.0,  // kPlaceOpen     待示教，deg
        70.0,   // kPlaceRetract  待示教，deg
    };
    const double wrist_target_[kStatusCount] = {
        0.5,  // kInit          待示教，归一化
        0.5,  // kPickApproach
        0.5,  // kPickClose
        0.5,  // kPickLift
        0.5,  // kPlaceApproach
        0.5,  // kPlaceOpen
        0.5,  // kPlaceRetract
    };

    // 夹爪 0mm 端是“夹紧”还是“张开”必须实机确认，确认后只改这一个开关。
    static constexpr bool kGripperZeroIsOpen = false;
    static constexpr double kGripperOpenMm = kGripperZeroIsOpen ? 0.0 : 60.0;
    static constexpr double kGripperCloseMm = kGripperZeroIsOpen ? 60.0 : 0.0;

    const double gripper_target_[kStatusCount] = {
        kGripperCloseMm,  // kInit：保持夹紧，避免运输中丢块
        kGripperOpenMm,   // kPickApproach
        kGripperCloseMm,  // kPickClose
        kGripperCloseMm,  // kPickLift
        kGripperCloseMm,  // kPlaceApproach
        kGripperOpenMm,   // kPlaceOpen
        kGripperOpenMm,   // kPlaceRetract
    };

    // 参数：4 个 joint 名 / 动作名 / 整条动作超时
    std::string big_arm_joint_name_ = "sky_block_big_arm_joint";
    std::string small_arm_joint_name_ = "sky_block_small_arm_joint";
    std::string wrist_joint_name_ = "sky_block_wrist_joint";
    std::string gripper_joint_name_ = "sky_block_gripper_joint";
    std::string action_name_ = "/sky_block/command";
    double command_timeout_s_ = 20.0;

    // 到位判定阈值与稳定时间（固定值）
    double big_arm_error_threshold_mm_ = 3.0;
    double big_arm_speed_threshold_mmps_ = 5.0;
    double small_arm_error_threshold_deg_ = 2.0;
    double small_arm_speed_threshold_degps_ = 5.0;
    double gripper_error_threshold_mm_ = 3.0;
    double gripper_speed_threshold_mmps_ = 5.0;
    double axis_settle_ms_ = 200.0;
    double gripper_open_settle_ms_ = 150.0;
    double gripper_close_settle_ms_ = 800.0;
    double wrist_settle_ms_ = 600.0;

    // 状态接口读回来的值
    double now_big_arm_mm_ = 0.0;
    double now_big_arm_mmps_ = 0.0;
    double now_small_arm_deg_ = 0.0;
    double now_small_arm_degps_ = 0.0;
    double now_wrist_ = 0.0;
    double now_gripper_mm_ = 0.0;
    double now_gripper_mmps_ = 0.0;

    // 每拍写给命令接口的目标
    double target_big_arm_mm_ = 0.0;
    double target_small_arm_deg_ = 0.0;
    double target_wrist_ = 0.5;
    double target_gripper_mm_ = 0.0;

    /**
     * @brief 通用稳定计时器
     *
     * timing=false 表示计时未开始；目标变化或条件不满足时由调用方清零重计。
     */
    struct SettleTimer
    {
        bool timing = false;
        std::chrono::steady_clock::time_point start{};
    };
    SettleTimer big_arm_timer_;
    SettleTimer small_arm_timer_;
    SettleTimer gripper_arrive_timer_;  ///< 夹爪张开到位（位置+速度）
    SettleTimer gripper_close_timer_;   ///< 夹爪夹紧（纯时间，夹住方块时位置到不了）
    SettleTimer wrist_timer_;           ///< 腕部舵机（纯时间，无反馈）

    SkyBlockFsm fsm_;

    /// FSM 当前状态的原子镜像，供 HandleGoal() 在回调线程里做合法性检查
    std::atomic<uint8_t> current_status_{static_cast<uint8_t>(SkyBlockStatus::kInit)};

    /// 当前请求的动作；初值 kCount 表示没有待处理动作
    std::atomic<uint8_t> action_status_{static_cast<uint8_t>(SkyBlockAction::kCount)};

    /// RT 线程置位：当前动作已完成；监控线程取走后清零
    std::atomic<bool> command_done_{false};

    /// 防重入：正在执行动作时拒绝新 goal
    std::atomic<bool> busy_{false};

    rclcpp_action::Server<sky_block_msgs::action::Command>::SharedPtr command_action_server_;
    std::thread monitor_thread_;
    std::atomic<bool> shutdown_{false};

    using CommandGoalHandle = rclcpp_action::ServerGoalHandle<sky_block_msgs::action::Command>;

    /// 把指定状态的四轴目标刷进后备存储；目标变化时清零对应计时器
    void ApplyTargets(uint8_t status);

    /// 指定状态的四轴是否全部到位
    bool IsStateArrived(uint8_t status);

    bool BigArmArrived();
    bool SmallArmArrived();
    bool GripperOpenArrived();
    bool GripperCloseSettled();
    bool WristSettled();

    /// 条件连续满足 settle_ms 才算稳定
    bool SettleCondition(bool condition, SettleTimer & timer, double settle_ms);
    /// 计时器从启动起是否已超过 delay_ms
    bool TimerElapsed(SettleTimer & timer, double delay_ms);

    /// 当前动作结束：清请求、置完成标志
    void FinishAction();

    rclcpp_action::GoalResponse HandleGoal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const sky_block_msgs::action::Command::Goal> goal);
    rclcpp_action::CancelResponse HandleCancel(const std::shared_ptr<CommandGoalHandle> goal_handle);
    void HandleAccepted(const std::shared_ptr<CommandGoalHandle> goal_handle);
    void MonitorGoal(const std::shared_ptr<CommandGoalHandle> goal_handle);
};

} // namespace sky_block
