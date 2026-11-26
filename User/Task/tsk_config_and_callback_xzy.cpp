#ifdef DEBUG_XZY

/**
 * @file tsk_config_and_callback.cpp
 * @brief 任务调度与底层回调：驱动初始化、接线、周期分频
 *
 * 分工照 R1：Chariot 只提供几个回调，周期分频（mod）写在这里。
 * TIM5 已经配成 1ms（PSC 240-1，ARR 1000-1，240MHz），所以 mod 就是乘数：
 *   1ms    控制 + CAN 发送 + USB 上行
 *   100ms  电机自身掉线检测 + 遥控接收机掉线检测
 *   100ms  上位机存活窗口
 * 判活窗口取 100ms 而不是贴着上位机的 10ms（100Hz）：窗口跟发送周期一般大
 * 就会相位打拍，偶发一个窗口整好一个包都不落，误判掉线。
 *
 * 变更记录：
 * 2026-11-25  CAN 重新分配：CAN1 底盘(0x205~0x208)、CAN2 地块+天块(0x201~0x204)、
 *             CAN3 腿(0x201~0x204)；新增 Fdcan3Callback，TaskInit 绑定 CAN3，
 *             Tim1msCanPeriodElapsedCallback 发送 CAN3 0x200 组帧；clamp 注释掉。
 * 2026-11-24  取消整车上行总门控，Send() 按 100Hz 固定调用；地块/腿/天块在各自
 *             校准完成前不填上行反馈，上位机读到 0；地块导轨目标改为每拍跟随
 *             上位机下发值，修复上位机先启动时校准后目标不生效的问题。
 */

#include <cstddef>
#include <cstdint>
#include <memory>

#include "Communication_Interface.hpp"
#include "Gripper/mod_gripper.h"
#include "drv_bsp.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "drv_uart.h"
#include "drv_usb.h"
#include "dvc_dwt.h"
#include "dvc_motor_instances.h"
#include "ita_chariot.h"
#include "tsk_config_and_callback.h"

namespace Task
{

// 全局初始化完成标志位
bool g_init_finished = false;

Chariot g_chariot;

namespace
{

uint8_t g_mod_alive_motor = 0;
uint16_t g_mod_alive_pc = 0;
uint8_t g_usb_send_mod = 0;

// 底层 USB 收到一包就进来，转发给战车层（存活计数也在里面）
void UsbRxCallback(uint8_t *data, uint16_t length)
{
    g_chariot.McuRxCallback(data, length);
}

// 通信中间件的发送回调是裸函数指针，只能绑无捕获函数
int64_t UsbSendCallback(uint8_t *data, size_t length)
{
    return Driver::UsbTransmitAsync(data, static_cast<uint16_t>(length)) == Driver::USB_Status::kOk ? static_cast<int64_t>(length) : -1;
}

// 接收机（CRSF）串口收到一包就进来，转发给战车层
void CrsfUart7Callback(uint8_t *data, uint16_t length)
{
    g_chariot.CrsfRxCallback(data, length);
}

// CAN1 上是底盘 4 轮：0x205~0x208
void Fdcan1Callback(Driver::FdcanRxBuffer *FDCAN_RxMessage)
{
    // 裸十六进制是真实 CAN 反馈 ID，与 MotorDjiId（1~8 的枚举）不是一回事
    switch (FDCAN_RxMessage->Header.Identifier)
    {
        case 0x205:
        {
            Device::g_motor.chassis_front_left.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x206:
        {
            Device::g_motor.chassis_front_right.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x207:
        {
            Device::g_motor.chassis_rear_left.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x208:
        {
            Device::g_motor.chassis_rear_right.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        default:
            break;
    }
}

// CAN2 上是 Earth Block + Sky Block：0x201~0x204
void Fdcan2Callback(Driver::FdcanRxBuffer *FDCAN_RxMessage)
{
    switch (FDCAN_RxMessage->Header.Identifier)
    {
        case 0x201:
        {
            Device::g_motor.earth_block.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x202:
        {
            Device::g_motor.sky_block_big_arm.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x203:
        {
            Device::g_motor.sky_block_small_arm.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x204:
        {
            Device::g_motor.sky_block_gripper.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        default:
            break;
    }
}

// CAN3 上是腿 4 关节：0x201~0x204
void Fdcan3Callback(Driver::FdcanRxBuffer *FDCAN_RxMessage)
{
    switch (FDCAN_RxMessage->Header.Identifier)
    {
        case 0x201:
        {
            Device::g_motor.leg_front_left.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x202:
        {
            Device::g_motor.leg_front_right.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x203:
        {
            Device::g_motor.leg_rear_left.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        case 0x204:
        {
            Device::g_motor.leg_rear_right.FdcanRxCpltCallback(FDCAN_RxMessage->Data);
            break;
        }
        default:
            break;
    }
}

/**
 * @brief TIM2 1ms 回调
 * @note Leg 规划对时序十分敏感，单开一个定时器专门给leg
 * 
 */
void Tim1msLegCallback()
{
    g_chariot.leg_.TimCalculatePeriodElapsedCallback();
}

/**
 * @brief TIM5 1ms 回调，周期分频都在这
 */
void Tim1msCallback()
{
    Device::DwtUpdate();

    g_chariot.TimCalculatePeriodElapsedCallback(); 

    // 入队分频到 100Hz：一包 64 字节装不下腿+底盘+遥控三帧，Send() 内部会拆成
    // 3 包；USB 每 ms 只抽 1 包（1000Hz），若每 ms 都入队就是 3000 包/s 灌进来，
    // 环里恒满，排在最后的遥控帧永远被丢。压到 100Hz 后入队 300 包/s << 1000 包/s。
    if (++g_usb_send_mod >= 10)
    {
        g_usb_send_mod = 0;
        // 校准完成前不上行:  免得把一堆 0 发给上位机
        // if (g_chariot.calibration_finished_)
        // {
            Middleware::g_usb_communication_interface.Send();
        // }
    }

    // 推一下 USB 发送环形缓冲，把上行帧真正发出去
    Driver::TimUsbSendPeriodElapsedCallback();

    Driver::Tim1msCanPeriodElapsedCallback();

    if (++g_mod_alive_motor >= 100)
    {
        g_mod_alive_motor = 0;
        g_chariot.Tim100msAlivePeriodElapsedCallback();
    }

    if (++g_mod_alive_pc >= 100)
    {
        g_mod_alive_pc = 0;
        g_chariot.Tim100msPcAlivePeriodElapsedCallback();
    }
}

} // namespace

} // namespace Task

void TaskInit()
{
    HAL_Delay(1000);

    // 板级上电：打开 DC5(5V) 给 CRSF 接收机供电，两路 DC24 保持关闭
    Driver::BspInit(Driver::kDc24LOff | Driver::kDc24ROff | Driver::kDc5On, 0.0f, 0.0f);

    // 驱动层初始化：使能 DWT 周期计数器（堵转消抖等计时靠它）
    Device::DwtInit();

    Driver::UsbInit(Task::UsbRxCallback);

    // 通信中间件绑上 USB 发送通道
    Middleware::g_usb_communication_interface.Init(Task::UsbSendCallback);

    Task::g_chariot.Init();

    // 绑定 CRSF 串口回调
    Driver::UartInit(&huart7, Task::CrsfUart7Callback, 64);
    
    // 电机对象先绑好再开 CAN 中断：反过来的话，FdcanInit 激活 RX 中断的瞬间
    // 电调正推反馈，回调里 manage_object 还是空指针
    Driver::FdcanInit(&hfdcan1, Task::Fdcan1Callback);
    Driver::FdcanInit(&hfdcan2, Task::Fdcan2Callback);
    Driver::FdcanInit(&hfdcan3, Task::Fdcan3Callback);

    // 定时器初始化：TIM5 挂 1ms 调度回调
    Driver::TimInit(&htim5, Task::Tim1msCallback);
    Driver::TimInit(&htim2, Task::Tim1msLegCallback);

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);
    HAL_TIM_Base_Start_IT(&htim2);

    // 标记初始化完成
    Task::g_init_finished = true;
}

/**
 * @brief 前台循环任务
 *
 */
void TaskLoop()
{
}

/************************ COPYRIGHT(C) NEUQ-RoboPioneers **************************/

#endif
