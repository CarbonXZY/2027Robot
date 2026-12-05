/**
 * @file    Communication_Interface.cpp
 * @author  Carbon
 * @date    2026-10-04
 * @brief   通信中间件实现：帧打包发送、收包解帧、CRC16 校验、按 id 分发
 */
#include "Communication_Interface.hpp"

#include <cassert>
#include <cstring>

#include "alg_crc.h"
#include "drv_irq.h"

namespace Middleware
{

void CommunicationInterface::Init(CommunicationFunction send)
{
    // 不可重入：绑定只在 bringup 时做一次，count_/used_ 归 Register 管，这里不动。
    send_function_ = send;
}

bool CommunicationInterface::Register(uint8_t id, const void *tx, void *rx, uint8_t tx_size, uint8_t rx_size)
{
    if (tx == nullptr && rx == nullptr)
    {
        assert(false);
        return false;
    }
    if (tx_size == 0 && rx_size == 0)
    {
        assert(false);
        return false;
    }
    if (Find(id) != nullptr)
    {
        assert(false);
        return false;
    }
    if (count_ >= kMaxFrames)
    {
        return false;
    }
    if (tx != nullptr && used_ + tx_size + kFrameOverhead > kBufferSize)
    {
        return false;
    }

    used_ += (tx == nullptr ? 0 : tx_size + kFrameOverhead);
    entries_[count_++] = Entry{id, tx, rx, tx_size, rx_size};
    return true;
}

CommunicationInterface::Entry *CommunicationInterface::Find(uint8_t id)
{
    for (size_t i = 0; i < count_; ++i)
    {
        if (entries_[i].id == id)
        {
            return &entries_[i];
        }
    }
    return nullptr;
}

void CommunicationInterface::Send()
{
    if (!send_function_ || count_ == 0)
    {
        return;
    }

    uint8_t *p = buffer_;
    for (size_t i = 0; i < count_; ++i)
    {
        if (entries_[i].tx == nullptr)
        {
            continue;
        }
        const size_t size  = entries_[i].tx_size;
        const size_t frame = kIdSize + size + kCrcSize;

        // 这一帧装不进本段就先发本段。因为只在帧边界上切，每段开头必定是 id。
        if (p != buffer_ && static_cast<size_t>(p - buffer_) + frame > kMaxSendSize)
        {
            send_function_(buffer_, static_cast<size_t>(p - buffer_));
            p = buffer_;
        }

        *p++ = entries_[i].id;
        {
            // 模块缓冲可能被更高优先级中断更新, 拷贝期间关中断保证取到完整的一帧
            Driver::IrqGuard guard;
            std::memcpy(p, entries_[i].tx, size);
        }
        const uint16_t crc = Algorithm::Crc16Ccitt::Calculate(p - kIdSize, kIdSize + size); // 覆盖 [id][data]
        p += size;
        *p++ = static_cast<uint8_t>(crc & 0xFF);
        *p++ = static_cast<uint8_t>(crc >> 8);
    }

    if (p != buffer_)
    {
        send_function_(buffer_, static_cast<size_t>(p - buffer_));
    }
}

void CommunicationInterface::RxRptlCallback(uint8_t *data, uint16_t length)
{
    // 一包就是完整的一批帧：帧长按 id 从 registry 查出，逐帧往前走，CRC 不过的那帧丢掉。
    Entry *e = nullptr;
    for (size_t i = 0; i + kFrameOverhead <= length; i += e->rx_size + kFrameOverhead)
    {
        e = Find(data[i]);
        if (e == nullptr || e->rx == nullptr)
        {
            break; // 未注册的 id，帧长无从得知
        }
        if (i + e->rx_size + kFrameOverhead > length)
        {
            break; // 不完整，丢掉
        }

        const uint16_t expect = static_cast<uint16_t>(data[i + kIdSize + e->rx_size] |
                                                      (static_cast<uint16_t>(data[i + kIdSize + e->rx_size + 1]) << 8));
        if (Algorithm::Crc16Ccitt::Calculate(data + i, kIdSize + e->rx_size) == expect)
        {
            // 模块读取方可能在别的中断里, 写入期间关中断保证它看到完整的一帧
            Driver::IrqGuard guard;
            std::memcpy(e->rx, data + i + kIdSize, e->rx_size);
        }
    }
}

CommunicationInterface g_usb_communication_interface;

} // namespace Middleware
