/**
 * @file    Communication_Interface.hpp
 * @author  Carbon
 * @date    2026-10-04
 * @brief   通信中间件：算法 <-> 通信，定长帧的打包 / 解包 / CRC16 / 按 id 分发
 */
#pragma once

#include <cstddef>
#include <cstdint>

// PC 端（桌面系统）才编译排布日志；嵌入式交叉编译时该宏不存在，整段日志代码
// 会被预处理掉，不引入 <cstdio>，也不影响固件。
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
#define COMM_INTERFACE_PC_SIDE 1
#endif

namespace Middleware
{

// 中间层：算法 <-> 通信。
//
// 线格式（每帧）：[id][data...][crc16_lo][crc16_hi]
//   id 1 字节；data 长度由 registry 按 id 查出（收侧用 rx_size），线上不带长度字段。
//   crc16 覆盖 [id][data...]
//
// 发送：控制线程调 Send()。首拍（以及注册表变化后的首拍）用 BFD 生成发送段表，
//       之后按表把所有已注册的 tx 帧打包后交给 send_function。
// 接收：RxRptlCallback() 交给底层 USB 注册，在接收线程里被回调，
//       由它就地把 buffer 里的帧解包、校验并分发到各 rx 结构体。
class CommunicationInterface
{
public:
    using CommunicationFunction = int64_t (*)(uint8_t *buf, size_t len);  // 发送字节，返回字节数

    void Init(CommunicationFunction send);

    // 注册一帧；tx/rx 可为空以支持只收/只发。失败返回 false。
    bool Register(uint8_t id, const void *tx, void *rx, uint8_t tx_size, uint8_t rx_size);

    void Send();

    // 接收回调：给底层 USB 用，收到一包就调进来。只解包 + 转发，不跨调用保留状态。
    // 帧长按 id 从 registry 查出，逐帧往前走；CRC 不过的那一帧直接丢掉。
    void RxRptlCallback(uint8_t *data, uint16_t length);

private:
    static constexpr size_t kMaxFrames  = 8;
    static constexpr size_t kBufferSize = 1024;  // 发送打包缓冲 / 全部上行帧总长上限

    static constexpr size_t kIdSize        = 1;
    static constexpr size_t kCrcSize       = 2;
    static constexpr size_t kFrameOverhead = kIdSize + kCrcSize;  // 每帧固定开销

    static_assert(kMaxFrames <= 255, "段表下标用 uint8_t 存放");

    // 单次交给 send_function 的字节上限，按对端接收缓冲的大小设。
    // 一包装不下就切成多段发，切点只在帧边界上，所以每段开头都是 id。
    static constexpr size_t kMaxSendSize = 64;

    struct Entry
    {
        uint8_t      id;
        const void * tx;
        void *       rx;
        uint8_t      tx_size;
        uint8_t      rx_size;
    };

    Entry *Find(uint8_t id);

    // 首拍生成发送段表：整帧装箱（段容量 kMaxSendSize），按帧重降序最佳适配。
    // 只依赖 id 和尺寸，与注册顺序无关。
    void   BuildSendPlan();
    size_t CollectSortedTx(uint8_t *sorted) const;  // 收集 tx 帧下标并按 (重量降序, id 升序) 排序
    size_t PackBestFitDecreasing(const uint8_t *sorted, size_t n, uint8_t *bin_of_item) const;  // 返回段数

#if defined(COMM_INTERFACE_PC_SIDE)
    void DumpSendPlan() const;  // 段表落到 COMM_INTERFACE_LAYOUT_LOG_PATH
#endif

    Entry  entries_[kMaxFrames]{};
    size_t count_ = 0;
    size_t used_  = 0;

    // 发送段表：全部是定长数组、无堆分配，PC 端与嵌入式端共用同一份实现。
    // initialized_ 为 false 表示段表失效：还没算过，或注册表变了。
    bool    initialized_ = false;
    uint8_t send_order_[kMaxFrames]{};         // 按发送顺序排列的 entries_ 下标
    uint8_t segment_begin_[kMaxFrames + 1]{};  // 第 s 段 = send_order_[begin[s] .. begin[s+1])
    size_t  segment_count_ = 0;                // 段数

    uint8_t buffer_[kBufferSize]{};  // 发送打包缓冲，仅控制线程访问

    CommunicationFunction send_function_{};
};

// 全局实例：chassis 与传输层共用同一个 CommunicationInterface
extern CommunicationInterface g_usb_communication_interface;

}  // namespace Middleware
