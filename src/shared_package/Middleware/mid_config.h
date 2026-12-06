/**
 * @file    mid_config.h
 * @author  Carbon
 * @date    2026-10-04
 * @brief   通信帧 id 总表 —— R2_PC 侧
 *
 * 线格式见 Communication_Interface.hpp：[id][data...][crc16_lo][crc16_hi]，id 全局唯一。
 * id 的唯一来源是本表，各设备在 on_init() 里用下面的枚举自注册。
 * 与下位机固件（R2_Embedded）各持一份，改 id 时两份要一起动。
 */
#pragma once

#include <cstdint>

namespace Middleware
{

enum class CommFrameId : uint8_t
{
    kChassis         = 1,  // 底盘：下行目标轮速 16B / 上行轮反馈 32B，双向
    kEarthBlockLeft  = 2,  // 左地块：下行目标位置+气泵目标 6B / 上行电机反馈+气泵状态 10B，双向
    kLeg             = 3,  // 腿：  下行目标位置 16B / 上行关节反馈 32B，双向
    kSkyBlock        = 4,  // 天空方块：下行四轴目标 16B / 上行三电机反馈 24B，双向
    // 5：遥控器已从协议中移除；代码保留在 src/Telecontrol，COLCON_IGNORE 排除编译
    kPhotoelectric   = 6,  // 光电开关：仅上行，4 路 0/1 位掩码 1B（bit0..bit3）
    kEarthBlockRight = 7,  // 右地块：帧格式与 kEarthBlockLeft 相同，双向
};

} // namespace Middleware
