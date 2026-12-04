/**
 * @file    photoelectric_system.cpp
 * @author  Carbon
 * @date    2026-12-01
 * @brief   光电开关链路实现：SensorInterface（收帧→state interface）+ ControllerInterface（→话题）
 */

#include "photoelectric/photoelectric_system.hpp"

#include <pluginlib/class_list_macros.hpp>

#include "mid_config.h"
#include "tsk_config_and_callback.hpp"

namespace photoelectric
{

using hardware_interface::CallbackReturn;

/* ==================== PhotoelectricSystem ==================== */

/**
 * @brief 读 URDF 参数：sensor 名，并检查 state interface 数量与包内路数一致
 */
CallbackReturn PhotoelectricSystem::on_init(const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SensorInterface::on_init(info) != CallbackReturn::SUCCESS)
    {
        return CallbackReturn::ERROR;
    }

    if (info.sensors.empty())
    {
        RCLCPP_ERROR(rclcpp::get_logger("PhotoelectricSystem"), "URDF 里缺 <sensor> 声明");
        return CallbackReturn::ERROR;
    }
    sensor_name_ = info.sensors[0].name;

    if (info.sensors[0].state_interfaces.size() != kSwitchCount)
    {
        RCLCPP_ERROR(rclcpp::get_logger("PhotoelectricSystem"),
                     "URDF sensor %s 声明了 %zu 个 state_interface，应为 %zu 个（kSwitchCount）",
                     sensor_name_.c_str(), info.sensors[0].state_interfaces.size(), kSwitchCount);
        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

/**
 * @brief 按 kStateNames 的顺序导出 state interface（接口全名 = sensor 名/后缀）
 */
std::vector<hardware_interface::StateInterface> PhotoelectricSystem::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    for (size_t i = 0; i < kSwitchCount; ++i)
    {
        interfaces.emplace_back(sensor_name_, kStateNames[i], &state_[i]);
    }
    return interfaces;
}

/**
 * @brief 绑定光电帧并打开 USB-CDC
 */
CallbackReturn PhotoelectricSystem::on_configure(const rclcpp_lifecycle::State &)
{
    // 指向全局实例；只收不发，所以 tx 传 nullptr、tx_size 传 0
    communication_interface_ = &Middleware::g_usb_communication_interface;

    if (!communication_interface_->Register(
            static_cast<uint8_t>(Middleware::CommFrameId::kPhotoelectric),
            nullptr, &rx_buffer_, 0, sizeof(rx_buffer_)))
    {
        RCLCPP_ERROR(rclcpp::get_logger("PhotoelectricSystem"), "绑定光电帧 id=%u 失败",
                     static_cast<uint8_t>(Middleware::CommFrameId::kPhotoelectric));
        return CallbackReturn::ERROR;
    }

    // 传入"进程正在关闭"的谓词：设备不在时 ros2_control_node 会卡死在构造期，
    // 收到 Ctrl+C 就据此结束等待并退出（详见 TaskInit 里的说明）
    if (!Task::TaskInit([] { return !rclcpp::ok(); }))
    {
        RCLCPP_ERROR(rclcpp::get_logger("PhotoelectricSystem"), "打开 USB-CDC 失败");
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(rclcpp::get_logger("PhotoelectricSystem"), "已绑定光电帧 id=%u（rx %zu 字节，%zu 路）",
                static_cast<uint8_t>(Middleware::CommFrameId::kPhotoelectric),
                sizeof(rx_buffer_), kSwitchCount);
    return CallbackReturn::SUCCESS;
}

CallbackReturn PhotoelectricSystem::on_activate(const rclcpp_lifecycle::State &)
{
    return CallbackReturn::SUCCESS;
}

CallbackReturn PhotoelectricSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 每拍把位掩码拆成 4 路 0/1 刷进 state interface
 * 数据在接收线程到达时已由 RxRptlCallback() 分发进 rx_buffer_，这里只做搬运。
 *
 * 链路判活与发送由 LegSystem::write() 里的 Task::TaskLoop() 统一驱动，
 * 本传感器不再重复调用，避免一个控制周期里多次 Send()。
 */
hardware_interface::return_type PhotoelectricSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
    for (size_t i = 0; i < kSwitchCount; ++i)
    {
        state_[i] = ((rx_buffer_.switches >> i) & 0x01U) != 0 ? 1.0 : 0.0;
    }

    return hardware_interface::return_type::OK;
}

/* ==================== PhotoelectricBroadcaster ==================== */

/**
 * @brief 声明参数
 */
controller_interface::CallbackReturn PhotoelectricBroadcaster::on_init()
{
    sensor_name_ = auto_declare<std::string>("sensor_name", "photoelectric");
    topic_ = auto_declare<std::string>("topic", "/photoelectric/state");

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 只发布，不认领任何命令接口
 */
controller_interface::InterfaceConfiguration PhotoelectricBroadcaster::command_interface_configuration() const
{
    return {controller_interface::interface_configuration_type::NONE, {}};
}

/**
 * @brief 认领 PhotoelectricSystem 导出的 sensor 的 state interface
 */
controller_interface::InterfaceConfiguration PhotoelectricBroadcaster::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (size_t i = 0; i < kSwitchCount; ++i)
    {
        cfg.names.push_back(sensor_name_ + "/" + kStateNames[i]);
    }
    return cfg;
}

controller_interface::CallbackReturn PhotoelectricBroadcaster::on_configure(const rclcpp_lifecycle::State &)
{
    publisher_ = get_node()->create_publisher<std_msgs::msg::UInt8MultiArray>(
        topic_, rclcpp::SensorDataQoS());

    RCLCPP_INFO(get_node()->get_logger(), "光电话题 %s（sensor %s）", topic_.c_str(), sensor_name_.c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PhotoelectricBroadcaster::on_activate(const rclcpp_lifecycle::State &)
{
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PhotoelectricBroadcaster::on_deactivate(const rclcpp_lifecycle::State &)
{
    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 每拍把 4 路 0/1 打包成 UInt8MultiArray 发出去
 * 下位机断链：不发，话题静默，等下一次 alive。
 */
controller_interface::return_type PhotoelectricBroadcaster::update(const rclcpp::Time &, const rclcpp::Duration &)
{
    if (!Task::g_mcu_alive)
    {
        return controller_interface::return_type::OK;
    }

    // INDIVIDUAL 下 state_interfaces_ 的顺序 = state_interface_configuration() 里 names 的顺序
    std_msgs::msg::UInt8MultiArray msg;
    msg.data.resize(kSwitchCount);
    for (size_t i = 0; i < kSwitchCount; ++i)
    {
        msg.data[i] = state_interfaces_[i].get_value() > 0.5 ? 1U : 0U;
    }

    publisher_->publish(msg);
    return controller_interface::return_type::OK;
}

} // namespace photoelectric

PLUGINLIB_EXPORT_CLASS(photoelectric::PhotoelectricSystem, hardware_interface::SensorInterface)
PLUGINLIB_EXPORT_CLASS(photoelectric::PhotoelectricBroadcaster, controller_interface::ControllerInterface)
