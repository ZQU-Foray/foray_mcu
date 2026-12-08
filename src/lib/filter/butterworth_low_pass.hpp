#ifndef LIB_FILTER_BUTTERWORTH_LOW_PASS_HPP
#define LIB_FILTER_BUTTERWORTH_LOW_PASS_HPP

#include <cmath>
#include <cstddef>

namespace filter
{

/**
 * @brief 二阶 Butterworth 低通：时间常数参数化、单精度、支持多通道。
 *
 *   1. **初始化阶段**：先用"时间常数"秒对输入做**时间平均**作为输出，避免首样本跳变
 *      污染下游；随后用该均值取稳态初值，进入正常阶段。
 *   2. **正常阶段**：双线性变换的状态变量形式（两个梯形积分器）。
 *   3. `时间常数 < 采样周期/2` 时退化为直通（截止频率超过约 90% 奈奎斯特，避免不稳定）。
 *
 * @note 为什么不用差分方程（直接型）：时间常数 3 s、1600 Hz 时直流增益的分母约 9e-8，
 *       与 float 的机器精度相当，系数一取整低通就错了，必须用 double。状态变量形式的
 *       传递函数完全相同，但系数是 g = tan(T/(√2·τ)) 的一次式与二次式，没有相近数相减，
 *       单精度就够，没有双精度 FPU 的芯片也能用。
 * @note 输出状态用补偿求和（Kahan）累加：每拍的增量可能小于状态的末位，直接相加会被
 *       舍掉，输出停在离输入约 2e-3（输入 9.8 时）的地方。编译时不能开 `-ffast-math`。
 * @note 与同目录 `ButterworthFilter` 的关系：后者按**截止频率**参数化、直接型、
 *       标量、从零初值起步，且当前**无任何消费者**。本组件是为"热路径 + 多通道 +
 *       初始化平均"语义新增的公共实现，两者暂并存；统一时以本组件为准，详见
 *       `Libraries/README.md`。两者描述的是同一个双线性变换公式，参数换算为
 *       `f_c = √2 / (2π·τ)`。
 * @note 无动态分配、无硬件/时间依赖。
 *
 * @tparam Channels 通道数（一次 `Filter` 调用同时处理的轴数）。取 2、3、9 等值。
 */
template <std::size_t Channels>
class ButterworthLowPass final
{
    static_assert(Channels >= 2U, "初始化阶段按上游语义组织状态，要求至少两个通道");

  public:
    /** @brief 配置：时间常数与采样周期，单位均为秒。 */
    struct Config final
    {
        float time_constant_seconds{0.0F};
        float sample_period_seconds{0.0F};
    };

    /**
   * @brief 计算系数并复位状态。
   * @param config 时间常数与采样周期。
   * @return 两者有限且为正时返回 true；否则保持未就绪并返回 false。
   */
    [[nodiscard]] bool init(const Config &config) noexcept
    {
        initialized_ = false;
        if (!std::isfinite(config.time_constant_seconds) || !(config.time_constant_seconds > 0.0F) ||
            !std::isfinite(config.sample_period_seconds) || !(config.sample_period_seconds > 0.0F))
        {
            return false;
        }

        time_constant_seconds_ = config.time_constant_seconds;
        sample_period_seconds_ = config.sample_period_seconds;
        compute_coefficients();
        reset();
        initialized_ = true;
        return true;
    }

    /** @brief 复位状态并重新进入初始化平均阶段。 */
    void reset() noexcept
    {
        for (std::size_t index = 0U; index < Channels; ++index)
        {
            state_[index] = ChannelState{};
        }
        average_count_ = 0U;
        priming_ = true;
    }

    [[nodiscard]] bool is_initialized() const noexcept
    {
        return initialized_;
    }

    /** @brief 是否仍处于初始化平均阶段（此时输出是时间平均，不是滤波结果）。 */
    [[nodiscard]] bool is_priming() const noexcept
    {
        return priming_;
    }

    /** @brief 一个通道的状态。 */
    struct ChannelState final
    {
        float slope{0.0F};        // 第一个积分器：正比于输出的变化率
        float output{0.0F};       // 第二个积分器；初始化阶段是输入的累加和
        float compensation{0.0F}; // output 累加时舍掉的低位
    };

    /**
   * @brief 组件内部状态快照（调试、离线回放逐段续算、检查点用）。
   * @note 快照里带上滤波器系数：恢复时用它校验"状态与配置同源"，避免用不同
   *       时间常数/采样周期恢复出一条静默发散的轨迹（上游 `VQFState` 不做该校验，
   *       这里是对上游的加固）。
   */
    struct InternalState final
    {
        ChannelState state[Channels]{};
        float coefficients[3]{};
        std::size_t average_count{0U};
        bool priming{true};
    };

    [[nodiscard]] InternalState get_internal_state() const noexcept
    {
        InternalState snapshot{};
        for (std::size_t index = 0U; index < Channels; ++index)
        {
            snapshot.state[index] = state_[index];
        }
        for (std::size_t index = 0U; index < 3U; ++index)
        {
            snapshot.coefficients[index] = coefficients_[index];
        }
        snapshot.average_count = average_count_;
        snapshot.priming = priming_;
        return snapshot;
    }

    /**
   * @brief 校验快照是否与当前配置同源（**不修改**任何状态）。
   * @return 组件已就绪、且快照系数与当前 Config/采样周期一致时返回 true。
   * @note 系数比较用相对容差（1e-6，约 8 个末位），允许跨构建/跨优化级别的末位差异，
   *       但能拦住"换了时间常数却用旧快照恢复"这类错误。
   * @note 提供给调用方做"先全部校验、再整体写入"的两阶段恢复，避免部分子状态
   *       已被写入、其余仍为旧值的混合态。
   */
    [[nodiscard]] bool is_internal_state_compatible(const InternalState &snapshot) const noexcept
    {
        if (!initialized_)
        {
            return false;
        }
        for (std::size_t index = 0U; index < 3U; ++index)
        {
            const float expected = coefficients_[index];
            if (!(std::fabs(snapshot.coefficients[index] - expected) <= 1.0e-6F * std::fabs(expected)))
            {
                return false;
            }
        }
        return true;
    }

    /**
   * @brief 恢复内部状态。
   * @param snapshot 先前由 `get_internal_state` 读出的快照。
   * @return 校验通过（见 `is_internal_state_compatible`）时写入并返回 true；
   *         否则不改动任何状态并返回 false。
   */
    [[nodiscard]] bool set_internal_state(const InternalState &snapshot) noexcept
    {
        if (!is_internal_state_compatible(snapshot))
        {
            return false;
        }

        for (std::size_t index = 0U; index < Channels; ++index)
        {
            state_[index] = snapshot.state[index];
        }
        average_count_ = snapshot.average_count;
        priming_ = snapshot.priming;
        return true;
    }

    /** @brief 输入输出分离滤波。 */
    void filter(const float input[Channels], float output[Channels]) noexcept
    {
        if (!initialized_ || input == nullptr || output == nullptr)
        {
            return;
        }
        filter_core(input, output);
    }

    /** @brief 就地滤波（本工程热路径主入口）。 */
    void filter(float values[Channels]) noexcept
    {
        if (!initialized_ || values == nullptr)
        {
            return;
        }
        filter_core(values, values);
    }

  private:
    /**
   * @brief 热路径核心（两个公开入口共用，强制内联以消除包装层）。
   * @note `-O0` 下普通成员函数不会被内联，而本组件在每个样本上要被调用 1–3 次；
   *       实测多一层包装调用会带来约 10% 的低通开销。`always_inline` 让两个公开
   *       入口不引入额外调用层，同时避免把循环体展开成两份。
   */
    [[gnu::always_inline]] inline void filter_core(const float input[Channels], float output[Channels]) noexcept
    {
        if (priming_)
        {
            prime(input, output);
            return;
        }

        if (pass_through_)
        {
            for (std::size_t channel = 0U; channel < Channels; ++channel)
            {
                output[channel] = input[channel];
            }
            return;
        }

        // 缓存系数 + 状态指针递进：避免每通道重复计算成员偏移与下标。
        const float a1 = coefficients_[0];
        const float a2 = coefficients_[1];
        const float a3 = coefficients_[2];
        ChannelState *state = state_;
        for (std::size_t channel = 0U; channel < Channels; ++channel)
        {
            const float error = input[channel] - state->output;
            const float slope = a1 * state->slope + a2 * error;
            const float half_step = a2 * state->slope + a3 * error;
            output[channel] = state->output + half_step;
            state->slope = 2.0F * slope - state->slope;
            accumulate(*state, 2.0F * half_step);
            ++state;
        }
    }

    /** @brief 补偿求和：output += increment，舍掉的低位留到下一次。 */
    [[gnu::always_inline]] static inline void accumulate(ChannelState &state, float increment) noexcept
    {
        const float corrected = increment - state.compensation;
        const float sum = state.output + corrected;
        state.compensation = (sum - state.output) - corrected;
        state.output = sum;
    }

    /** @brief 状态变量形式的系数：a1 = 1/(1 + g(g + √2))，a2 = g·a1，a3 = g·a2。 */
    void compute_coefficients() noexcept
    {
        constexpr float SQRT2{1.41421356F};

        pass_through_ = time_constant_seconds_ < sample_period_seconds_ / 2.0F;
        if (pass_through_)
        {
            coefficients_[0] = 0.0F;
            coefficients_[1] = 0.0F;
            coefficients_[2] = 1.0F;
            return;
        }

        // 截止频率 f_c = √2/(2π·τ)，g = tan(π·f_c·T)
        const float g = std::tan(sample_period_seconds_ / (SQRT2 * time_constant_seconds_));
        coefficients_[0] = 1.0F / (1.0F + g * (g + SQRT2));
        coefficients_[1] = g * coefficients_[0];
        coefficients_[2] = g * coefficients_[1];
    }

    /** @brief 初始化平均阶段：累加求均值，达到时间常数后用均值取稳态初值。 */
    void prime(const float input[Channels], float output[Channels]) noexcept
    {
        ++average_count_;
        const float count = static_cast<float>(average_count_);
        for (std::size_t channel = 0U; channel < Channels; ++channel)
        {
            accumulate(state_[channel], input[channel]);
            output[channel] = state_[channel].output / count;
        }
        if (count * sample_period_seconds_ >= time_constant_seconds_)
        {
            for (std::size_t channel = 0U; channel < Channels; ++channel)
            {
                // 稳态：变化率为 0，输出等于均值，进入正常阶段时没有跳变。
                state_[channel] = ChannelState{0.0F, output[channel], 0.0F};
            }
            priming_ = false;
        }
    }

    float coefficients_[3]{};
    ChannelState state_[Channels]{};
    float time_constant_seconds_{0.0F};
    float sample_period_seconds_{0.0F};
    std::size_t average_count_{0U};
    bool pass_through_{false};
    bool initialized_{false};
    bool priming_{true};
};

} // namespace filter

#endif // LIB_FILTER_BUTTERWORTH_LOW_PASS_HPP
