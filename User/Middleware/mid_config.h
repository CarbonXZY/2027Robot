/**
 * @file    mid_config.h
 * @author  Carbon
 * @date    2026-10-04
 * @brief   通信帧 id 总表 —— MCU 侧
 *
 * 线格式见 Communication_Interface.hpp：[id][data...][crc16_lo][crc16_hi]，id 全局唯一。
 * id 的唯一来源是本表，各模块在 Init() 里用下面的枚举自注册。
 * 与上位机 R2_PC 各持一份，改 id 时两份要一起动。
 *
 * Register() 撞 id：Debug 下 assert、Release 下静默返回 false。
 */
#pragma once

#include <cstdint>

namespace Middleware
{

    enum class CommFrameId : uint8_t
    {
        kChassis = 1,       // 底盘：下行目标轮速 16B / 上行轮反馈 32B，双向
        kEarthBlockLeft = 2,    // Earth Block：下行目标位置+气泵目标 6B / 上行电机反馈+气泵状态 10B，双向
        kLeg = 3,           // 腿：  下行目标位置 16B / 上行关节反馈 32B，双向
        kSkyBlock = 4,      // Sky Block：四轴目标 16B / 三电机反馈 24B，双向
        // 5：遥控器已从协议中移除；代码保留在 User/Module/Telecontrol，不参与编译
        kPhotoelectric = 6, // 光电开关：仅上行，4 路 0/1 位掩码 1B（固件侧待实现发送）
        kEarthBlockRight = 7,   // 第二套地块：帧格式与 kEarthBlockLeft 相同
    };

} // namespace Middleware
