/**
 * @file    photoelectric_system.hpp
 * @author  Carbon
 * @date    2026-12-01
 * @brief   光电开关链路：MCU 上行 0/1 位掩码 → state interface → ROS2 话题
 *
 * 分两层，和现有传感器包的分工一致：
 * - PhotoelectricSystem：SensorInterface，只读。绑定 CommunicationInterface 的 id=6 帧，
 *   read() 把 4 路 0/1 刷进 state interface。不碰话题、也没有 node。
 * - PhotoelectricBroadcaster：ControllerInterface，认领 photoelectric/sw0..sw3，
 *   每拍打包成 std_msgs/UInt8MultiArray 发出去；下位机断链时静默不发布。
 *
 * 光电帧的线格式必须与 R2_Embedded 固件逐字节一致：
 *   uint8_t switches;   // bit0..bit3 依次对应第 1..4 路，1 = 遮挡/触发
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/sensor_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "Communication_Interface.hpp"

namespace photoelectric
{

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 光电开关路数，与 URDF <sensor> 的 state_interface 数量一致
 */
inline constexpr size_t kSwitchCount = 4;

#pragma pack(push, 1)
/**
 * @brief 光电开关帧载荷（线格式，布局不能动）
 *
 * bit0..bit3 依次对应第 1..4 路，高位保留填 0；
 * 1 = 遮挡/触发，0 = 未遮挡（与固件约定一致）。
 */
struct PhotoelectricRx
{
    uint8_t switches;
};
#pragma pack(pop)

static_assert(sizeof(PhotoelectricRx) == 1, "线格式必须与 R2_Embedded 固件一致");
static_assert(kSwitchCount <= 8, "位掩码只有 1 字节，路数不能超过 8");

/**
 * @brief 导出的 state interface 后缀名，顺序即 state_interfaces_ 的顺序
 *
 * 两个类都按这张表来：PhotoelectricSystem 按它导出，PhotoelectricBroadcaster 按它认领。
 * 表改了要一起改，URDF 里 <sensor> 的 <state_interface> 也要同步。
 */
inline constexpr const char * kStateNames[kSwitchCount] = {
    "sw0", "sw1", "sw2", "sw3",
};

/**
 * @brief 光电开关硬件层（ros2_control SensorInterface，只读）
 *
 * 只做数据搬运：CommunicationInterface 收帧 → read() 刷进 state interface。
 * state interface 是 double，所以这里的 0/1 也按 double 存。
 */
class PhotoelectricSystem : public hardware_interface::SensorInterface
{
public:
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    // URDF <sensor name="...">，state interface 的前缀
    std::string sensor_name_;

    // 绑定到 CommunicationInterface 的接收结构体
    PhotoelectricRx rx_buffer_{};

    // 借出去的 state interface 后备存储，按 kStateNames 顺序
    double state_[kSwitchCount]{};

    // 指向全局实例 g_usb_communication_interface
    Middleware::CommunicationInterface * communication_interface_ = nullptr;
};

/**
 * @brief 光电开关广播器（ros2_control ControllerInterface）
 *
 * 认领 PhotoelectricSystem 导出的 photoelectric/sw0..sw3，每拍打包成
 * std_msgs/UInt8MultiArray 发到话题上；下位机断链时静默不发布。
 */
class PhotoelectricBroadcaster : public controller_interface::ControllerInterface
{
public:
    controller_interface::CallbackReturn on_init() override;
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    // 参数：sensor_name 要与 URDF <sensor name="..."> 一致
    std::string sensor_name_ = "photoelectric";
    std::string topic_ = "/photoelectric/state";

    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr publisher_;
};

} // namespace photoelectric
