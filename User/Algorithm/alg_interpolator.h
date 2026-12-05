/**
 * @file    alg_interpolator.h
 * @author  lyh
 * @date    2026-10-14
 * @brief   两点间插值, 支持线性/多项式/S型曲线
 */

#ifndef ALG_INTERPOLATOR_H
#define ALG_INTERPOLATOR_H

/* Includes ------------------------------------------------------------------*/

#include <cmath>
#include <cstdint>

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

namespace Algorithm
{

// 插值曲线类型, 定步长与时间基插值共用
enum class InterpolatorType
{
    kLinear = 0,
    kPolynomial,
    kSigmoid,
};

/**
 * @brief 两点间插值
 *        以起始点与终止点为两端, 在step步内过渡
 *        now_ = start_ + (end_ - start_) * Ease(count_ / step_)
 *        曲线的区别只体现在Ease对进度的映射上, 两端始终严格取到起始点与终止点
 *        无构造函数, 实例化后须调用Reset进行初始化
 */
class InterpolatorFixedStep
{
public:
    //

    using Type = InterpolatorType;

    /**
     * @brief 插值初始化
     *
     * @param start 起始点
     * @param end 终止点
     * @param step 总步数, 不得为0, 最小为1
     * @param type 曲线类型
     */
    void Reset(float start, float end, uint32_t step, Type type = Type::kLinear)
    {
        start_ = start;
        end_ = end;
        // step不得为0, 最小为1
        step_ = (step == 0) ? 1 : step;
        type_ = type;
        count_ = 0;
        is_finished_ = false;
        Calculate();
    }

    // 读变量

    // 获取当前插值结果
    float GetNow() const { return (now_); }
    // 获取上一次插值结果
    float GetPrev() const { return (prev_); }
    // 获取起始点
    float GetStart() const { return (start_); }
    // 获取终止点
    float GetEnd() const { return (end_); }
    // 获取总步数, 恒大于等于1
    uint32_t GetStep() const { return (step_); }
    // 获取当前步数
    uint32_t GetCount() const { return (count_); }
    // 获取插值进度, 取值范围[0, 1]
    float GetProgress() const { return (static_cast<float>(count_) / static_cast<float>(step_)); }
    // 获取插值是否结束
    bool IsFinished() const { return is_finished_; }
    // 获取曲线类型
    Type GetType() const { return (type_); }

    // 写变量

    // 设定起始点, 会据此重新计算当前插值结果
    void SetStart(float start)
    {
        start_ = start;
        Calculate();
    }
    // 设定终止点, 会据此重新计算当前插值结果
    void SetEnd(float end)
    {
        end_ = end;
        Calculate();
    }
    // 直接跳转到第count步, 会据此重新计算当前插值结果, 超界时自动限幅
    void SetCount(uint32_t count)
    {
        count_ = (count > step_) ? step_ : count;
        Calculate();
    }
    // 设定曲线类型, 会据此重新计算当前插值结果
    void SetType(Type type)
    {
        type_ = type;
        Calculate();
    }
    // 设定S型曲线陡峭程度
    void SetSigmoidSteepness(float steepness)
    {
        sigmoid_steepness_ = steepness;
        Calculate();
    }

    // 每次调用前进一步, 并返回当前插值结果, 已结束时保持终止点
    float Update()
    {
        prev_ = now_;
        if (count_ < step_)
        {
            count_++;
            Calculate();
        }

        return (now_);
    }

protected:
    // 常量

    // S型曲线的陡峭程度, 越大越接近阶跃, 越小越接近线性, 建议取值[4, 20]
    float sigmoid_steepness_ = 8.0f;

    // 内部变量

    // 曲线类型
    Type type_ = Type::kLinear;
    // 起始点
    float start_ = 0.0f;
    // 终止点
    float end_ = 0.0f;
    // 总步数, 恒大于等于1
    uint32_t step_ = 1;
    // 当前步数
    uint32_t count_ = 0;
    // 当前插值结果
    float now_ = 0.0f;
    // 上一次插值结果
    float prev_ = 0.0f;

    bool is_finished_ = true;

    // 内部函数

    /**
     * @brief 曲线映射, 将归一化进度按指定曲线映射为输出进度
     *        此函数为纯函数, 便于单独复用或测试
     *
     * @param progress 归一化进度, 定义域[0, 1], 超界时自动限幅
     * @param type 曲线类型
     * @return float 映射后的进度, 值域[0, 1], 两端严格取到0与1
     */
    float Ease(float progress, Type type)
    {
        // 限幅, 同时挡住曲线在端点处的舍入误差
        if (progress <= 0.0f)
        {
            return (0.0f);
        }
        if (progress >= 1.0f)
        {
            return (1.0f);
        }

        switch (type)
        {
            case Type::kPolynomial:
            {
                // 三次平滑, p^2 * (3 - 2p), 两端一阶导为0, 起步与收尾无速度突变
                return (progress * progress * (3.0f - 2.0f * progress));
            }
            case Type::kSigmoid:
            {
                // 逻辑斯蒂曲线, 在两端各取一点后归一化, 保证首尾严格为0与1
                const float half = 0.5f;
                const float start = 1.0f / (1.0f + std::exp(sigmoid_steepness_ * half));
                const float end = 1.0f / (1.0f + std::exp(-sigmoid_steepness_ * half));
                const float now = 1.0f / (1.0f + std::exp(-sigmoid_steepness_ * (progress - half)));

                return ((now - start) / (end - start));
            }
            case Type::kLinear:
            default:
            {
                return (progress);
            }
        }
    }

    /**
     * @brief 由当前步数重新计算插值结果
     *        使用绝对位置计算而非累加, 避免逐步累加的浮点漂移
     */
    void Calculate()
    {
        now_ = start_ + (end_ - start_) * Ease(static_cast<float>(count_) / static_cast<float>(step_), type_);
        if ((count_ >= step_))
        {
            is_finished_ = true;
        }
    }
};

/**
 * @brief 两点间插值, 按真实经过时间推进
 *        以起始点与终止点为两端, 在duration秒内过渡
 *        now_ = start_ + (end_ - start_) * Ease(elapsed_ / duration_)
 *        曲线的区别只体现在Ease对进度的映射上, 两端始终严格取到起始点与终止点
 *        不依赖控制周期恒定, 每次Update传入真实经过时间
 *        无构造函数, 实例化后须调用Reset进行初始化
 *
 * @tparam T 位置量类型
 */
template <typename T>
class InterpolatorTime
{
public:
    using Type = InterpolatorType;

    /**
     * @brief 插值初始化
     *
     * @param start 起始点
     * @param end 终止点
     * @param duration 总时长, s, 不得为负, 非有限值或小于等于0视为零距离, 立即完成
     * @param type 曲线类型
     */
    void Reset(T start, T end, double duration, Type type = Type::kLinear)
    {
        start_ = start;
        end_ = end;
        type_ = type;
        elapsed_ = 0.0;
        // duration非法或不为正时按零距离处理, 避免除零
        duration_ = (std::isfinite(duration) && duration > 0.0) ? duration : 0.0;
        if ((duration_ <= 0.0))
        {
            // 零距离无需过渡, 直接落在终止点
            now_ = end_;
            prev_ = now_;
            is_finished_ = true;
        }
        else
        {
            now_ = start_;
            prev_ = now_;
            is_finished_ = false;
        }
    }

    // 读变量

    // 获取当前插值结果
    T GetNow() const { return (now_); }
    // 获取上一次插值结果
    T GetPrev() const { return (prev_); }
    // 获取起始点
    T GetStart() const { return (start_); }
    // 获取终止点
    T GetEnd() const { return (end_); }
    // 获取总时长, s, 恒大于等于0
    double GetDuration() const { return (duration_); }
    // 获取已运行时长, s
    double GetElapsed() const { return (elapsed_); }
    // 获取插值进度, 取值范围[0, 1]
    double GetProgress() const { return (duration_ > 0.0 ? elapsed_ / duration_ : 1.0); }
    // 获取插值是否结束
    bool IsFinished() const { return is_finished_; }
    // 获取曲线类型
    Type GetType() const { return (type_); }

    // 写变量

    // 设定起始点, 会据此重新计算当前插值结果
    void SetStart(T start)
    {
        start_ = start;
        Calculate();
    }
    // 设定终止点, 会据此重新计算当前插值结果
    void SetEnd(T end)
    {
        end_ = end;
        Calculate();
    }
    // 直接跳转到已运行elapsed秒, 会据此重新计算当前插值结果, 超界时自动限幅
    void SetElapsed(double elapsed)
    {
        elapsed_ = (elapsed < 0.0) ? 0.0 : ((elapsed > duration_) ? duration_ : elapsed);
        Calculate();
    }
    // 设定曲线类型, 会据此重新计算当前插值结果
    void SetType(Type type)
    {
        type_ = type;
        Calculate();
    }
    // 设定S型曲线陡峭程度, 会据此重新计算当前插值结果
    void SetSigmoidSteepness(double steepness)
    {
        sigmoid_steepness_ = steepness;
        Calculate();
    }

    /**
     * @brief 按真实经过时间前进一步, 并返回当前插值结果, 已结束时保持终止点
     *
     * @param delta_time_s 距上次调用的真实经过时间, s, 非正数或非有限值忽略
     * @return T 当前插值结果
     */
    T Update(double delta_time_s)
    {
        prev_ = now_;
        // 非正数与非有限值一并挡住
        if (is_finished_ || !(delta_time_s > 0.0) || !std::isfinite(delta_time_s))
        {
            return (now_);
        }

        elapsed_ += delta_time_s;
        Calculate();

        return (now_);
    }

protected:
    // 常量

    // S型曲线的陡峭程度, 越大越接近阶跃, 越小越接近线性, 建议取值[4, 20]
    double sigmoid_steepness_ = 8.0;

    // 内部变量

    // 曲线类型
    Type type_ = Type::kLinear;
    // 起始点
    T start_ = T{};
    // 终止点
    T end_ = T{};
    // 总时长, s, 恒大于等于0
    double duration_ = 0.0;
    // 已运行时长, s
    double elapsed_ = 0.0;
    // 当前插值结果
    T now_ = T{};
    // 上一次插值结果
    T prev_ = T{};

    bool is_finished_ = true;

    // 内部函数

    /**
     * @brief 曲线映射, 将归一化进度按指定曲线映射为输出进度
     *        此函数为纯函数, 便于单独复用或测试
     *
     * @param progress 归一化进度, 定义域[0, 1], 超界时自动限幅
     * @param type 曲线类型
     * @return double 映射后的进度, 值域[0, 1], 两端严格取到0与1
     */
    double Ease(double progress, Type type) const
    {
        // 限幅, 同时挡住曲线在端点处的舍入误差
        if (progress <= 0.0)
        {
            return (0.0);
        }
        if (progress >= 1.0)
        {
            return (1.0);
        }

        switch (type)
        {
            case Type::kPolynomial:
            {
                // 三次平滑, p^2 * (3 - 2p), 两端一阶导为0, 起步与收尾无速度突变
                return (progress * progress * (3.0 - 2.0 * progress));
            }
            case Type::kSigmoid:
            {
                // 逻辑斯蒂曲线, 在两端各取一点后归一化, 保证首尾严格为0与1
                const double half = 0.5;
                const double start = 1.0 / (1.0 + std::exp(sigmoid_steepness_ * half));
                const double end = 1.0 / (1.0 + std::exp(-sigmoid_steepness_ * half));
                const double now = 1.0 / (1.0 + std::exp(-sigmoid_steepness_ * (progress - half)));

                return ((now - start) / (end - start));
            }
            case Type::kLinear:
            default:
            {
                return (progress);
            }
        }
    }

    /**
     * @brief 由当前已运行时长重新计算插值结果
     *        使用绝对位置计算而非累加, 避免逐步累加的浮点漂移
     */
    void Calculate()
    {
        // 到时后吸附到终点, 保证收尾时严格取到终止点
        if ((duration_ <= 0.0) || (elapsed_ >= duration_))
        {
            elapsed_ = duration_;
            now_ = end_;
            is_finished_ = true;

            return;
        }

        now_ = start_ + static_cast<T>((end_ - start_) * Ease(elapsed_ / duration_, type_));
    }
};

} // namespace Algorithm

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

#endif

/************************ COPYRIGHT(C) NEUQ-RoboPioneers **************************/
