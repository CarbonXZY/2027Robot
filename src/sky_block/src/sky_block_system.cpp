/**
 * @file    sky_block_system.cpp
 * @author  lyh
 * @date    2026-11-27
 * @brief   天空方块硬件层 + 控制层实现
 */

#include "sky_block/sky_block_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <mid_config.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tsk_config_and_callback.hpp>

namespace sky_block
{

using hardware_interface::CallbackReturn;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

namespace
{

/// URDF 里约定的 4 个 joint 名，按 AxisIndex 排列
constexpr std::array<const char *, kAxisCount> kExpectedJointNames = {
    "sky_block_big_arm_joint",
    "sky_block_small_arm_joint",
    "sky_block_wrist_joint",
    "sky_block_gripper_joint",
};

/// 大臂/小臂/腕/夹爪在固件里的物理限幅
constexpr double kBigArmMinMm = 0.0;
constexpr double kBigArmMaxMm = 390.0;
constexpr double kSmallArmMinDeg = -60.0;
constexpr double kSmallArmMaxDeg = 150.0;
constexpr double kWristMin = 0.0;
constexpr double kWristMax = 1.0;
constexpr double kGripperMinMm = 0.0;
constexpr double kGripperMaxMm = 60.0;

}  // namespace

// ---------------- SkyBlockSystem（硬件层） ----------------

/**
 * @brief 初始化：按名称校验并映射 4 个 joint
 *
 * 不依赖 URDF 里的声明顺序，避免以后调整 URDF 时接口错位。
 */
CallbackReturn SkyBlockSystem::on_init(const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
    {
        return CallbackReturn::ERROR;
    }

    if (info.joints.size() != kAxisCount)
    {
        RCLCPP_ERROR(rclcpp::get_logger("SkyBlockSystem"),
                     "天空方块需要 %zu 个 joint，URDF 里声明了 %zu 个",
                     kAxisCount, info.joints.size());
        return CallbackReturn::ERROR;
    }

    for (size_t axis = 0; axis < kAxisCount; ++axis)
    {
        const std::string expected = kExpectedJointNames[axis];
        auto it = std::find_if(info.joints.begin(), info.joints.end(),
                               [&expected](const auto & joint) { return joint.name == expected; });
        if (it == info.joints.end())
        {
            RCLCPP_ERROR(rclcpp::get_logger("SkyBlockSystem"), "URDF 缺少 joint %s", expected.c_str());
            return CallbackReturn::ERROR;
        }
        joint_names_[axis] = it->name;
    }

    return CallbackReturn::SUCCESS;
}

/**
 * @brief 借出 4 个 joint 的位置/速度状态接口
 */
std::vector<hardware_interface::StateInterface> SkyBlockSystem::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> ifs;
    for (size_t axis = 0; axis < kAxisCount; ++axis)
    {
        ifs.emplace_back(joint_names_[axis], HW_IF_POSITION, &now_position_[axis]);
        ifs.emplace_back(joint_names_[axis], HW_IF_VELOCITY, &now_velocity_[axis]);
    }
    return ifs;
}

/**
 * @brief 借出 4 个 joint 的位置命令接口
 */
std::vector<hardware_interface::CommandInterface> SkyBlockSystem::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> ifs;
    for (size_t axis = 0; axis < kAxisCount; ++axis)
    {
        ifs.emplace_back(joint_names_[axis], HW_IF_POSITION, &target_[axis]);
    }
    return ifs;
}

/**
 * @brief 绑定 id=4 通信帧并打开 USB-CDC
 */
CallbackReturn SkyBlockSystem::on_configure(const rclcpp_lifecycle::State &)
{
    communication_interface_ = &Middleware::g_usb_communication_interface;

    if (!communication_interface_->Register(
            static_cast<uint8_t>(Middleware::CommFrameId::kSkyBlock),
            &tx_buffer_, &rx_buffer_, sizeof(tx_buffer_), sizeof(rx_buffer_)))
    {
        RCLCPP_ERROR(rclcpp::get_logger("SkyBlockSystem"), "绑定帧 id=%u 失败",
                     static_cast<uint8_t>(Middleware::CommFrameId::kSkyBlock));
        return CallbackReturn::ERROR;
    }

    // 传入“进程正在关闭”的谓词：设备不在时 ros2_control_node 会卡死在构造期，
    // 收到 Ctrl+C 就据此结束等待并退出
    if (!Task::TaskInit([] { return !rclcpp::ok(); }))
    {
        RCLCPP_ERROR(rclcpp::get_logger("SkyBlockSystem"), "打开 USB-CDC 失败");
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(rclcpp::get_logger("SkyBlockSystem"), "已绑定天空方块帧 id=%u（tx %zu 字节 / rx %zu 字节）",
                static_cast<uint8_t>(Middleware::CommFrameId::kSkyBlock),
                sizeof(tx_buffer_), sizeof(rx_buffer_));
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkyBlockSystem::on_activate(const rclcpp_lifecycle::State &)
{
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkyBlockSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 把 rx_buffer_ 里的值刷进状态接口
 *
 * 腕部舵机没有反馈，状态接口镜像最近一次下发的指令值，速度为 0。
 */
hardware_interface::return_type SkyBlockSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
    now_position_[kBigArm] = static_cast<double>(rx_buffer_.big_arm.position);
    now_velocity_[kBigArm] = static_cast<double>(rx_buffer_.big_arm.velocity);

    now_position_[kSmallArm] = static_cast<double>(rx_buffer_.small_arm.position);
    now_velocity_[kSmallArm] = static_cast<double>(rx_buffer_.small_arm.velocity);

    now_position_[kWrist] = static_cast<double>(tx_buffer_.wrist_target);
    now_velocity_[kWrist] = 0.0;

    now_position_[kGripper] = static_cast<double>(rx_buffer_.gripper.position);
    now_velocity_[kGripper] = static_cast<double>(rx_buffer_.gripper.velocity);

    return hardware_interface::return_type::OK;
}

/**
 * @brief 把命令接口里的目标写进 tx_buffer_
 *
 * 发送由 LegSystem::write() 里的 Task::TaskLoop() 统一触发，这里只更新本帧数据，
 * 避免同一帧被重复发送。写之前按固件限幅再夹一次，防止异常值上线。
 */
hardware_interface::return_type SkyBlockSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
    tx_buffer_.big_arm_target_mm =
        static_cast<float>(std::clamp(target_[kBigArm], kBigArmMinMm, kBigArmMaxMm));
    tx_buffer_.small_arm_target_deg =
        static_cast<float>(std::clamp(target_[kSmallArm], kSmallArmMinDeg, kSmallArmMaxDeg));
    tx_buffer_.wrist_target =
        static_cast<float>(std::clamp(target_[kWrist], kWristMin, kWristMax));
    tx_buffer_.gripper_target_mm =
        static_cast<float>(std::clamp(target_[kGripper], kGripperMinMm, kGripperMaxMm));
    return hardware_interface::return_type::OK;
}

// ---------------- SkyBlockController（控制层） ----------------

/**
 * @brief 析构：停掉监控线程，避免 joinable 的 std::thread 析构触发 std::terminate
 */
SkyBlockController::~SkyBlockController()
{
    shutdown_.store(true);
    if (monitor_thread_.joinable())
    {
        monitor_thread_.join();
    }
}

/**
 * @brief 读参数、初始化状态机、把目标对齐到收纳位
 */
controller_interface::CallbackReturn SkyBlockController::on_init()
{
    big_arm_joint_name_ = auto_declare<std::string>("big_arm_joint", big_arm_joint_name_);
    small_arm_joint_name_ = auto_declare<std::string>("small_arm_joint", small_arm_joint_name_);
    wrist_joint_name_ = auto_declare<std::string>("wrist_joint", wrist_joint_name_);
    gripper_joint_name_ = auto_declare<std::string>("gripper_joint", gripper_joint_name_);

    action_name_ = auto_declare<std::string>("action_name", action_name_);
    command_timeout_s_ = auto_declare<double>("command_timeout", command_timeout_s_);

    fsm_.controller_ = this;
    fsm_.Init(static_cast<uint8_t>(SkyBlockStatus::kCount),
              static_cast<uint8_t>(SkyBlockStatus::kInit));
    current_status_.store(fsm_.GetNowStatusSerial());

    // 初始目标与收纳位一致，第一拍不会因为目标从 0 跳变而多走一段
    target_big_arm_mm_ = big_arm_target_[static_cast<size_t>(SkyBlockStatus::kInit)];
    target_small_arm_deg_ = small_arm_target_[static_cast<size_t>(SkyBlockStatus::kInit)];
    target_wrist_ = wrist_target_[static_cast<size_t>(SkyBlockStatus::kInit)];
    target_gripper_mm_ = gripper_target_[static_cast<size_t>(SkyBlockStatus::kInit)];

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 建天空方块 Action 服务端
 */
controller_interface::CallbackReturn SkyBlockController::on_configure(const rclcpp_lifecycle::State &)
{
    command_action_server_ = rclcpp_action::create_server<sky_block_msgs::action::Command>(
        get_node(), action_name_,
        [this](const rclcpp_action::GoalUUID & uuid,
               std::shared_ptr<const sky_block_msgs::action::Command::Goal> goal)
        { return HandleGoal(uuid, goal); },
        [this](const std::shared_ptr<CommandGoalHandle> goal_handle)
        { return HandleCancel(goal_handle); },
        [this](const std::shared_ptr<CommandGoalHandle> goal_handle)
        { HandleAccepted(goal_handle); });

    RCLCPP_INFO(get_node()->get_logger(), "天空方块动作 %s", action_name_.c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 停掉监控线程并释放 Action 服务端，方便重配置
 */
controller_interface::CallbackReturn SkyBlockController::on_cleanup(const rclcpp_lifecycle::State &)
{
    shutdown_.store(true);
    if (monitor_thread_.joinable())
    {
        monitor_thread_.join();
    }
    command_action_server_.reset();
    shutdown_.store(false);
    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 认领 4 个 joint 的位置命令接口
 */
controller_interface::InterfaceConfiguration SkyBlockController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    cfg.names.push_back(big_arm_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(small_arm_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(wrist_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(gripper_joint_name_ + "/" + HW_IF_POSITION);
    return cfg;
}

/**
 * @brief 认领 4 个 joint 的位置/速度状态接口
 *
 * 顺序必须与 SkyBlockSystem::export_state_interfaces() 一致：
 * 大臂 pos/vel、小臂 pos/vel、腕 pos/vel、夹爪 pos/vel。
 */
controller_interface::InterfaceConfiguration SkyBlockController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    cfg.names.push_back(big_arm_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(big_arm_joint_name_ + "/" + HW_IF_VELOCITY);
    cfg.names.push_back(small_arm_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(small_arm_joint_name_ + "/" + HW_IF_VELOCITY);
    cfg.names.push_back(wrist_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(wrist_joint_name_ + "/" + HW_IF_VELOCITY);
    cfg.names.push_back(gripper_joint_name_ + "/" + HW_IF_POSITION);
    cfg.names.push_back(gripper_joint_name_ + "/" + HW_IF_VELOCITY);
    return cfg;
}

/**
 * @brief 每拍：读状态 → 走一拍状态机 → 写四轴目标
 */
controller_interface::return_type SkyBlockController::update(const rclcpp::Time &, const rclcpp::Duration &)
{
    // 下位机断链：整个控制循环停手，状态机冻结，等链路恢复再继续
    if (!Task::g_mcu_alive)
    {
        return controller_interface::return_type::OK;
    }

    // INDIVIDUAL 下 state_interfaces_ 的顺序 = state_interface_configuration() 里 names 的顺序
    now_big_arm_mm_ = state_interfaces_[0].get_value();
    now_big_arm_mmps_ = state_interfaces_[1].get_value();
    now_small_arm_deg_ = state_interfaces_[2].get_value();
    now_small_arm_degps_ = state_interfaces_[3].get_value();
    now_wrist_ = state_interfaces_[4].get_value();
    now_gripper_mm_ = state_interfaces_[6].get_value();
    now_gripper_mmps_ = state_interfaces_[7].get_value();

    fsm_.TimStatusPeriodElapsedCallback();
    current_status_.store(fsm_.GetNowStatusSerial());

    command_interfaces_[0].set_value(target_big_arm_mm_);
    command_interfaces_[1].set_value(target_small_arm_deg_);
    command_interfaces_[2].set_value(target_wrist_);
    command_interfaces_[3].set_value(target_gripper_mm_);

    return controller_interface::return_type::OK;
}

/**
 * @brief 把指定状态的四轴目标刷进后备存储
 *
 * 目标变化时清零对应计时器，保证“稳定时间”从新目标生效时刻开始算。
 */
void SkyBlockController::ApplyTargets(uint8_t status)
{
    const double big = big_arm_target_[status];
    const double small = small_arm_target_[status];
    const double wrist = wrist_target_[status];
    const double gripper = gripper_target_[status];

    if (std::fabs(big - target_big_arm_mm_) > 1e-9)
    {
        target_big_arm_mm_ = big;
        big_arm_timer_.timing = false;
    }
    if (std::fabs(small - target_small_arm_deg_) > 1e-9)
    {
        target_small_arm_deg_ = small;
        small_arm_timer_.timing = false;
    }
    if (std::fabs(wrist - target_wrist_) > 1e-9)
    {
        target_wrist_ = wrist;
        wrist_timer_.timing = false;
    }
    if (std::fabs(gripper - target_gripper_mm_) > 1e-9)
    {
        target_gripper_mm_ = gripper;
        gripper_arrive_timer_.timing = false;
        gripper_close_timer_.timing = false;
    }
}

/**
 * @brief 指定状态是否四轴全部到位
 *
 * kInit/kPickLift/kPlaceApproach/kPlaceRetract 不判夹爪：kInit 的夹爪目标为夹紧，
 * 若此时手里有块则永远到不了闭合位，判了会让 HOME 必然超时。
 */
bool SkyBlockController::IsStateArrived(uint8_t status)
{
    switch (static_cast<SkyBlockStatus>(status))
    {
    case SkyBlockStatus::kInit:
    case SkyBlockStatus::kPickLift:
    case SkyBlockStatus::kPlaceApproach:
    case SkyBlockStatus::kPlaceRetract:
        return BigArmArrived() && SmallArmArrived() && WristSettled();

    case SkyBlockStatus::kPickApproach:
        return BigArmArrived() && SmallArmArrived() && GripperOpenArrived() && WristSettled();

    case SkyBlockStatus::kPickClose:
        return GripperCloseSettled() && WristSettled();

    case SkyBlockStatus::kPlaceOpen:
        return GripperOpenArrived() && WristSettled();

    default:
        return false;
    }
}

/**
 * @brief 大臂到位：位置误差与速度都在阈值内并保持 axis_settle_ms_
 */
bool SkyBlockController::BigArmArrived()
{
    const bool in_position =
        std::fabs(now_big_arm_mm_ - target_big_arm_mm_) <= big_arm_error_threshold_mm_;
    const bool slow_enough = std::fabs(now_big_arm_mmps_) <= big_arm_speed_threshold_mmps_;
    return SettleCondition(in_position && slow_enough, big_arm_timer_, axis_settle_ms_);
}

/**
 * @brief 小臂到位：位置误差与速度都在阈值内并保持 axis_settle_ms_
 */
bool SkyBlockController::SmallArmArrived()
{
    const bool in_position =
        std::fabs(now_small_arm_deg_ - target_small_arm_deg_) <= small_arm_error_threshold_deg_;
    const bool slow_enough = std::fabs(now_small_arm_degps_) <= small_arm_speed_threshold_degps_;
    return SettleCondition(in_position && slow_enough, small_arm_timer_, axis_settle_ms_);
}

/**
 * @brief 夹爪张开到位：位置误差与速度都在阈值内并保持 gripper_open_settle_ms_
 */
bool SkyBlockController::GripperOpenArrived()
{
    const bool in_position =
        std::fabs(now_gripper_mm_ - target_gripper_mm_) <= gripper_error_threshold_mm_;
    const bool slow_enough = std::fabs(now_gripper_mmps_) <= gripper_speed_threshold_mmps_;
    return SettleCondition(in_position && slow_enough, gripper_arrive_timer_, gripper_open_settle_ms_);
}

/**
 * @brief 夹爪夹紧：只按时间判定
 *
 * 夹住方块后夹爪顶在方块上，位置永远到不了目标，位置判定会一直失败。
 */
bool SkyBlockController::GripperCloseSettled()
{
    return TimerElapsed(gripper_close_timer_, gripper_close_settle_ms_);
}

/**
 * @brief 腕部舵机稳定：没有反馈，只能按目标生效后的固定延时判定
 */
bool SkyBlockController::WristSettled()
{
    return TimerElapsed(wrist_timer_, wrist_settle_ms_);
}

/**
 * @brief 条件连续满足 settle_ms 才算稳定
 *
 * 条件一旦不满足就清零，下次满足时重新计时，避免“擦边”误判。
 */
bool SkyBlockController::SettleCondition(bool condition, SettleTimer & timer, double settle_ms)
{
    if (!condition)
    {
        timer.timing = false;
        return false;
    }

    const auto now = std::chrono::steady_clock::now();
    if (!timer.timing)
    {
        timer.timing = true;
        timer.start = now;
        return false;
    }

    return std::chrono::duration<double, std::milli>(now - timer.start).count() >= settle_ms;
}

/**
 * @brief 计时器从启动起是否已超过 delay_ms
 */
bool SkyBlockController::TimerElapsed(SettleTimer & timer, double delay_ms)
{
    const auto now = std::chrono::steady_clock::now();
    if (!timer.timing)
    {
        timer.timing = true;
        timer.start = now;
        return false;
    }

    return std::chrono::duration<double, std::milli>(now - timer.start).count() >= delay_ms;
}

/**
 * @brief 当前动作结束：清请求、置完成标志
 */
void SkyBlockController::FinishAction()
{
    action_status_.store(static_cast<uint8_t>(SkyBlockAction::kCount));
    command_done_.store(true);
}

/**
 * @brief goal 回调：校验起始状态 + 防重入，立刻返回
 *
 * HOME 只接受空闲状态；动作执行期间 busy_ 为真，新的 goal 一律拒绝。
 * 动作超时后 busy_ 释放，此时发 HOME 可以把卡住的机构拉回收纳位。
 */
rclcpp_action::GoalResponse SkyBlockController::HandleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const sky_block_msgs::action::Command::Goal> goal)
{
    if (goal->status >= static_cast<uint8_t>(SkyBlockAction::kCount))
    {
        RCLCPP_WARN(rclcpp::get_logger("SkyBlockController"),
                    "收到非法天空方块 Action 状态 %u", goal->status);
        return rclcpp_action::GoalResponse::REJECT;
    }

    const uint8_t now_status = current_status_.load();
    const bool is_pickup = goal->status == static_cast<uint8_t>(SkyBlockAction::kPickup);
    const bool is_place = goal->status == static_cast<uint8_t>(SkyBlockAction::kPlace);
    const bool is_home = goal->status == static_cast<uint8_t>(SkyBlockAction::kHome);

    const bool start_allowed =
        (is_pickup && (now_status == static_cast<uint8_t>(SkyBlockStatus::kInit) ||
                       now_status == static_cast<uint8_t>(SkyBlockStatus::kPlaceRetract))) ||
        (is_place && now_status == static_cast<uint8_t>(SkyBlockStatus::kPickLift)) ||
        is_home;

    if (!start_allowed)
    {
        RCLCPP_WARN(rclcpp::get_logger("SkyBlockController"),
                    "天空方块 Action 与当前状态不匹配：action=%u, state=%u",
                    goal->status, now_status);
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (busy_.exchange(true))
    {
        return rclcpp_action::GoalResponse::REJECT;
    }

    action_status_.store(goal->status);
    command_done_.store(false);

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

/**
 * @brief cancel 回调：多段航点中途取消语义复杂，暂不支持
 */
rclcpp_action::CancelResponse SkyBlockController::HandleCancel(const std::shared_ptr<CommandGoalHandle>)
{
    return rclcpp_action::CancelResponse::REJECT;
}

/**
 * @brief accepted 回调：起监控线程等结果
 */
void SkyBlockController::HandleAccepted(const std::shared_ptr<CommandGoalHandle> goal_handle)
{
    // 上一条 goal 的监控线程此时已结束，先回收再起新的，
    // 否则给 joinable 的 std::thread 赋新值会触发 std::terminate
    if (monitor_thread_.joinable())
    {
        monitor_thread_.join();
    }
    monitor_thread_ = std::thread([this, goal_handle]() { MonitorGoal(goal_handle); });
}

/**
 * @brief 监控线程体：等到位（带超时）后回 result
 */
void SkyBlockController::MonitorGoal(const std::shared_ptr<CommandGoalHandle> goal_handle)
{
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(command_timeout_s_);

    while (!command_done_.load() && !shutdown_.load() && rclcpp::ok() &&
           std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (shutdown_.load() || !rclcpp::ok())
    {
        busy_.store(false);
        return;
    }

    const bool done = command_done_.exchange(false);
    busy_.store(false);

    // 超时要清掉残留动作，否则状态机会继续按旧动作往下一段推进
    if (!done)
    {
        action_status_.store(static_cast<uint8_t>(SkyBlockAction::kCount));
    }

    auto result = std::make_shared<sky_block_msgs::action::Command::Result>();
    result->success = done;
    result->message = done ? "done" : "timeout";

    if (done)
    {
        goal_handle->succeed(result);
    }
    else
    {
        goal_handle->abort(result);
    }
}

// ---------------- SkyBlockFsm ----------------

/**
 * @brief 状态机周期回调，节奏由 launch 的 update_rate 决定（100Hz）
 */
void SkyBlockFsm::TimStatusPeriodElapsedCallback()
{
    status_[now_status_serial_].count_time++;

    if (controller_ == nullptr)
    {
        return;
    }

    const uint8_t action = controller_->action_status_.load();

    // HOME 只在空闲时被接受：任意状态直接切回收纳位
    if (action == static_cast<uint8_t>(SkyBlockAction::kHome) &&
        now_status_serial_ != static_cast<uint8_t>(SkyBlockStatus::kInit))
    {
        SetStatus(static_cast<uint8_t>(SkyBlockStatus::kInit));
        return;
    }

    controller_->ApplyTargets(now_status_serial_);

    switch (static_cast<SkyBlockStatus>(now_status_serial_))
    {
    case SkyBlockStatus::kInit:
    {
        if (controller_->IsStateArrived(now_status_serial_))
        {
            if (action == static_cast<uint8_t>(SkyBlockAction::kPickup))
            {
                SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPickApproach));
            }
            else if (action == static_cast<uint8_t>(SkyBlockAction::kHome))
            {
                controller_->FinishAction();
            }
        }
        break;
    }
    case SkyBlockStatus::kPickApproach:
    {
        if (action == static_cast<uint8_t>(SkyBlockAction::kPickup) &&
            controller_->IsStateArrived(now_status_serial_))
        {
            SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPickClose));
        }
        break;
    }
    case SkyBlockStatus::kPickClose:
    {
        // 夹紧顶住方块，位置到不了目标，只用时间判定
        if (action == static_cast<uint8_t>(SkyBlockAction::kPickup) &&
            controller_->IsStateArrived(now_status_serial_))
        {
            SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPickLift));
        }
        break;
    }
    case SkyBlockStatus::kPickLift:
    {
        if (controller_->IsStateArrived(now_status_serial_))
        {
            if (action == static_cast<uint8_t>(SkyBlockAction::kPickup))
            {
                controller_->FinishAction();
            }
            else if (action == static_cast<uint8_t>(SkyBlockAction::kPlace))
            {
                SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPlaceApproach));
            }
        }
        break;
    }
    case SkyBlockStatus::kPlaceApproach:
    {
        if (action == static_cast<uint8_t>(SkyBlockAction::kPlace) &&
            controller_->IsStateArrived(now_status_serial_))
        {
            SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPlaceOpen));
        }
        break;
    }
    case SkyBlockStatus::kPlaceOpen:
    {
        if (action == static_cast<uint8_t>(SkyBlockAction::kPlace) &&
            controller_->IsStateArrived(now_status_serial_))
        {
            SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPlaceRetract));
        }
        break;
    }
    case SkyBlockStatus::kPlaceRetract:
    {
        if (controller_->IsStateArrived(now_status_serial_))
        {
            if (action == static_cast<uint8_t>(SkyBlockAction::kPlace))
            {
                controller_->FinishAction();
            }
            else if (action == static_cast<uint8_t>(SkyBlockAction::kPickup))
            {
                // 空手状态下可以直接开始下一次取块
                SetStatus(static_cast<uint8_t>(SkyBlockStatus::kPickApproach));
            }
        }
        break;
    }
    default:
        break;
    }
}

}  // namespace sky_block

PLUGINLIB_EXPORT_CLASS(sky_block::SkyBlockSystem, hardware_interface::SystemInterface)
PLUGINLIB_EXPORT_CLASS(sky_block::SkyBlockController, controller_interface::ControllerInterface)
