/**
 * @file ita_chariot.h
 * @brief 整车组合：把各机构绑到一起，对上层只暴露几个回调
 *
 * 周期分频（mod）写在 tsk 里，这里只负责「一拍该干什么」。
 */

#ifndef ITA_CHARIOT_H
#define ITA_CHARIOT_H

#include <cstdint>

#include "mod_chassis.h"
#include "mod_leg.h"
// #include "mod_leg_with_ema.h"
#include "mod_earth_block.h"
#include "mod_sky_block.h"
#include "mod_telecontrol.h"

class Chariot
{
public:
    Chariot();

    Module::LegPurePidInteract leg_;
    Module::Chassis chassis_;
    Module::Telecontrol telecontrol_;
    Module::EarthBlock earth_block_;
    Module::SkyBlock sky_block_;

    // 上位机链路存活，由 100ms 窗口刷新
    bool pc_is_alive_ = false;

    // 全车校准完成标志，1ms 周期刷新；未完成前不向上位机回传
    bool calibration_finished_ = false;

    void Init();

    // 底层 USB 接收回调：记一次存活并转发给通信中间件
    void McuRxCallback(uint8_t *data, uint16_t length);

    // 接收机串口回调：CRSF 原始字节
    void CrsfRxCallback(uint8_t *data, uint16_t length);

    // 1ms：腿控制 + 底盘控制 + 遥控刷帧 + CAN 发送 + USB 上行
    void TimCalculatePeriodElapsedCallback();

    // 100ms：电机自身掉线检测 + 遥控接收机掉线检测
    void Tim100msAlivePeriodElapsedCallback();

    // 100ms：上位机存活窗口
    void Tim100msPcAlivePeriodElapsedCallback();

private:
    uint32_t alive_flag_ = 0;
    uint32_t pre_alive_flag_ = 0;
};

#endif
