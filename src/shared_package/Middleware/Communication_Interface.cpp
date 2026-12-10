/**
 * @file    Communication_Interface.cpp
 * @author  Carbon
 * @date    2026-10-04
 * @brief   通信中间件实现：帧打包发送、收包解帧、CRC16 校验、按 id 分发
 */
#include "Communication_Interface.hpp"

#include <algorithm>
#include <cstring>

#include "alg_crc.h"

#if defined(COMM_INTERFACE_PC_SIDE)
#include <cstdio>

// 日志默认写到本源文件所在目录（即 Middleware/ 下）。CMake 构建下 __FILE__ 是
// 绝对路径，所以运行时会固定落到源码的 Middleware 目录；目录不可写时退回进程
// 工作目录。可用 -DCOMM_INTERFACE_LAYOUT_LOG_PATH=\"绝对路径\" 显式指定。
#ifndef COMM_INTERFACE_LAYOUT_LOG_FILENAME
#define COMM_INTERFACE_LAYOUT_LOG_FILENAME "communication_layout.csv"
#endif

namespace
{

// 打开排布日志：优先用户指定的路径，其次本源文件所在目录，最后进程工作目录。
std::FILE *OpenLayoutLog()
{
#ifdef COMM_INTERFACE_LAYOUT_LOG_PATH
    if (std::FILE *fp = std::fopen(COMM_INTERFACE_LAYOUT_LOG_PATH, "w"))
    {
        return fp;
    }
#endif

    const char *file   = __FILE__;
    const char *slash  = std::strrchr(file, '/');
    const char *bslash = std::strrchr(file, '\\');
    if (bslash != nullptr && (slash == nullptr || bslash > slash))
    {
        slash = bslash;
    }
    if (slash != nullptr)
    {
        char      path[512];
        const int dir_len = static_cast<int>(slash - file);
        std::snprintf(path, sizeof path, "%.*s/%s", dir_len, file, COMM_INTERFACE_LAYOUT_LOG_FILENAME);
        if (std::FILE *fp = std::fopen(path, "w"))
        {
            return fp;
        }
    }

    return std::fopen(COMM_INTERFACE_LAYOUT_LOG_FILENAME, "w");
}

}  // namespace
#endif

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
            return false;
        }
        if (tx_size == 0 && rx_size == 0)
        {
            return false;
        }
        if (Find(id) != nullptr) // id 不允许重复注册，否则 Find() 是 first-match-wins，后面的永远被遮住
        {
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
        initialized_ = false; // 注册表变了，段表留到下次 Send 重建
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

        // 首拍（以及注册表变化后的首拍）生成一次发送段表；之后每拍只按表打包。
        if (!initialized_)
        {
            BuildSendPlan();
            initialized_ = true;
#if defined(COMM_INTERFACE_PC_SIDE)
            DumpSendPlan();
#endif
        }

        // 按段表发送：段内帧序已经排好，这里不再判断切点。
        for (size_t s = 0; s < segment_count_; ++s)
        {
            uint8_t *p = buffer_;
            for (size_t k = segment_begin_[s]; k < segment_begin_[s + 1]; ++k)
            {
                const Entry &e = entries_[send_order_[k]];
                *p++ = e.id;
                std::memcpy(p, e.tx, e.tx_size);
                const uint16_t crc = Algorithm::Crc16Ccitt::Calculate(p - kIdSize, kIdSize + e.tx_size); // 覆盖 [id][data]
                p += e.tx_size;
                *p++ = static_cast<uint8_t>(crc & 0xFF);
                *p++ = static_cast<uint8_t>(crc >> 8);
            }
            send_function_(buffer_, static_cast<size_t>(p - buffer_));
        }
    }

    /**
     * @brief 收集所有 tx 帧的 entries_ 下标，按 (帧重降序, id 升序) 排序。
     * @param sorted 输出数组，容量至少 kMaxFrames
     * @return tx 帧数，也是 sorted 的有效长度
     */
    size_t CommunicationInterface::CollectSortedTx(uint8_t *sorted) const
    {
        size_t n = 0;
        for (size_t i = 0; i < count_; ++i)
        {
            if (entries_[i].tx != nullptr)
            {
                sorted[n++] = static_cast<uint8_t>(i);
            }
        }

        // 重量在比较时现算，不额外存数组。id 唯一，比较器不会出现等价元素。
        std::sort(sorted, sorted + n, [this](uint8_t a, uint8_t b)
                  {
                      const uint16_t wa = static_cast<uint16_t>(entries_[a].tx_size + kFrameOverhead);
                      const uint16_t wb = static_cast<uint16_t>(entries_[b].tx_size + kFrameOverhead);
                      if (wa != wb)
                      {
                          return wa > wb; // 重量降序
                      }
                      return entries_[a].id < entries_[b].id; // 同重按 id 升序
                  });

        return n;
    }

    /**
     * @brief 最佳适配装箱（BFD）：把已排序的帧装进容量 kMaxSendSize 的段。
     * @param sorted      按 (重量降序, id 升序) 排好的 entries_ 下标
     * @param n           帧数
     * @param bin_of_item 输出：sorted[k] 所属段号，容量至少 n
     * @return 段数
     */
    size_t CommunicationInterface::PackBestFitDecreasing(const uint8_t *sorted, size_t n, uint8_t *bin_of_item) const
    {
        // remaining[b] 是第 b 段剩余容量；0 表示该段已被超大帧独占。
        uint16_t remaining[kMaxFrames]{};
        size_t bin_count = 0;

        for (size_t k = 0; k < n; ++k)
        {
            const Entry &e = entries_[sorted[k]];
            const uint16_t w = static_cast<uint16_t>(e.tx_size + kFrameOverhead);

            if (w > kMaxSendSize)
            {
                // 帧不能从中间切开（对端按 id 整帧解析），超上限就独占一段。
                remaining[bin_count] = 0;
                bin_of_item[k] = static_cast<uint8_t>(bin_count++);
                continue;
            }

            size_t best = bin_count;
            uint16_t best_rem = 0xFFFF;
            for (size_t b = 0; b < bin_count; ++b)
            {
                if (remaining[b] >= w && static_cast<uint16_t>(remaining[b] - w) < best_rem)
                {
                    best = b;
                    best_rem = static_cast<uint16_t>(remaining[b] - w);
                }
            }
            if (best == bin_count) // 没有放得下的段：开新段
            {
                remaining[bin_count] = static_cast<uint16_t>(kMaxSendSize);
                best = bin_count;
                ++bin_count;
            }
            remaining[best] = static_cast<uint16_t>(remaining[best] - w);
            bin_of_item[k] = static_cast<uint8_t>(best);
        }

        return bin_count;
    }

    /**
     * @brief 生成发送段表：先把 tx 帧排序，再装箱，最后展平成一维发送顺序。
     * 单帧超过段上限时独占一段（保持原 Send 的语义）。
     */
    void CommunicationInterface::BuildSendPlan()
    {
        uint8_t sorted[kMaxFrames]{};
        const size_t n = CollectSortedTx(sorted);

        uint8_t bin_of_item[kMaxFrames]{}; // 排序后第 k 帧所在段
        const size_t bin_count = PackBestFitDecreasing(sorted, n, bin_of_item);

        // 展平成发送顺序：段按开段顺序，段内保持排序后的顺序。
        size_t pos = 0;
        for (size_t b = 0; b < bin_count; ++b)
        {
            segment_begin_[b] = static_cast<uint8_t>(pos);
            for (size_t k = 0; k < n; ++k)
            {
                if (bin_of_item[k] == b)
                {
                    send_order_[pos++] = sorted[k];
                }
            }
        }
        segment_begin_[bin_count] = static_cast<uint8_t>(pos);
        segment_count_ = bin_count;
    }

#if defined(COMM_INTERFACE_PC_SIDE)
    /**
     * @brief 把段表以 CSV 写到 Middleware/communication_layout.csv（一行一个包）。
     *        源码目录不可写时退回进程工作目录。
     *        只在 PC 端编译；嵌入式端整段不参与编译。
     */
    void CommunicationInterface::DumpSendPlan() const
    {
        std::FILE *fp = OpenLayoutLog();
        if (fp == nullptr)
        {
            return; // 打不开就算了，不能因为日志影响控制
        }

        std::fprintf(fp, "segment,segment_bytes,capacity,frame_count,frames\n");

        for (size_t s = 0; s < segment_count_; ++s)
        {
            size_t bytes = 0;
            unsigned frame_count = 0;
            for (size_t k = segment_begin_[s]; k < segment_begin_[s + 1]; ++k)
            {
                bytes += static_cast<size_t>(entries_[send_order_[k]].tx_size) + kFrameOverhead;
                ++frame_count;
            }

            std::fprintf(fp, "%u,%u,%u,%u,\"", static_cast<unsigned>(s), static_cast<unsigned>(bytes),
                         static_cast<unsigned>(kMaxSendSize), frame_count);
            for (size_t k = segment_begin_[s]; k < segment_begin_[s + 1]; ++k)
            {
                const Entry &e = entries_[send_order_[k]];
                std::fprintf(fp, "%s%u(%uB)",
                             k == segment_begin_[s] ? "" : ";",
                             static_cast<unsigned>(e.id),
                             static_cast<unsigned>(e.tx_size) + static_cast<unsigned>(kFrameOverhead));
            }
            std::fprintf(fp, "\"\n");
        }

        std::fclose(fp);
    }
#endif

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
                std::memcpy(e->rx, data + i + kIdSize, e->rx_size);
            }
        }
    }

    CommunicationInterface g_usb_communication_interface;

} // namespace Middleware
