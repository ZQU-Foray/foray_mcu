// filter::ButterworthLowPass：与双精度差分方程（参考实现）逐点对照、长时间常数下没有死区、
// 初始化阶段取平均、直通、快照续算、参数检查。
#include "lib/filter/butterworth_low_pass.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>

namespace
{

using LowPass = filter::ButterworthLowPass<2U>;

/** 双精度的转置直接 II 型，从稳态 x0 开始；传递函数与被测组件相同。 */
class Reference
{
  public:
    Reference(double time_constant, double period, double x0)
    {
        const double sqrt2 = std::sqrt(2.0);
        const double c = std::tan(period / (sqrt2 * time_constant));
        const double denominator = c * c + sqrt2 * c + 1.0;
        b0_ = c * c / denominator;
        a1_ = 2.0 * (c * c - 1.0) / denominator;
        a2_ = (1.0 - sqrt2 * c + c * c) / denominator;
        first_ = x0 * (1.0 - b0_);
        second_ = x0 * (b0_ - a2_);
    }

    double filter(double x)
    {
        const double y = b0_ * x + first_;
        first_ = 2.0 * b0_ * x - a1_ * y + second_;
        second_ = b0_ * x - a2_ * y;
        return y;
    }

  private:
    double b0_{};
    double a1_{};
    double a2_{};
    double first_{};
    double second_{};
};

/** 喂常数直到初始化阶段结束。 */
void prime(LowPass &low_pass, float first, float second)
{
    const float input[2]{first, second};
    float output[2]{};
    while (low_pass.is_priming())
    {
        low_pass.filter(input, output);
        assert(std::fabs(output[0] - first) < 2.0e-6F && std::fabs(output[1] - second) < 2.0e-6F);
    }
}

/** 重力量级的直流上叠加慢变、快变与噪声，跑 10 分钟。 */
void matches_reference(float time_constant, float period)
{
    LowPass low_pass;
    assert(low_pass.init({time_constant, period}));
    prime(low_pass, 9.8F, -0.5F);
    Reference first{static_cast<double>(time_constant), static_cast<double>(period), static_cast<double>(9.8F)};
    Reference second{static_cast<double>(time_constant), static_cast<double>(period), static_cast<double>(-0.5F)};

    std::mt19937 generator{1U};
    std::normal_distribution<float> noise{0.0F, 0.05F};
    double worst = 0.0;
    const auto steps = static_cast<std::uint32_t>(600.0F / period);
    for (std::uint32_t index = 0U; index < steps; ++index)
    {
        const double t = static_cast<double>(index) * static_cast<double>(period);
        float values[2]{9.8F + static_cast<float>(0.3 * std::sin(0.2 * t)) + noise(generator),
                        -0.5F + static_cast<float>(2.0 * std::sin(5.0 * t)) + noise(generator)};
        const double expected[2]{first.filter(static_cast<double>(values[0])),
                                 second.filter(static_cast<double>(values[1]))};
        low_pass.filter(values);
        worst = std::max(worst, std::fabs(static_cast<double>(values[0]) - expected[0]));
        worst = std::max(worst, std::fabs(static_cast<double>(values[1]) - expected[1]));
    }
    assert(worst < 1.0e-5);
}

/** 没有噪声的小阶跃也要走完：每拍增量小于输出的末位，不补偿就停在半路。 */
void no_dead_band()
{
    LowPass low_pass;
    assert(low_pass.init({3.0F, 1.0F / 1600.0F}));
    prime(low_pass, 9.8F, 1.0F);
    float values[2]{};
    for (std::uint32_t index = 0U; index < 1600U * 60U; ++index)
    {
        values[0] = 9.801F;
        values[1] = 1.0001F;
        low_pass.filter(values);
    }
    assert(std::fabs(values[0] - 9.801F) < 3.0e-6F);
    assert(std::fabs(values[1] - 1.0001F) < 1.0e-6F);
}

void priming_averages()
{
    LowPass low_pass;
    assert(low_pass.init({1.0F, 0.25F})); // 4 个样本
    const float inputs[4]{1.0F, 3.0F, 5.0F, 7.0F};
    const float averages[4]{1.0F, 2.0F, 3.0F, 4.0F};
    for (std::uint32_t index = 0U; index < 4U; ++index)
    {
        assert(low_pass.is_priming());
        float values[2]{inputs[index], -inputs[index]};
        low_pass.filter(values);
        assert(values[0] == averages[index] && values[1] == -averages[index]);
    }
    assert(!low_pass.is_priming());
    float values[2]{4.0F, -4.0F}; // 从均值的稳态起步，没有跳变
    low_pass.filter(values);
    assert(values[0] == 4.0F && values[1] == -4.0F);
}

void pass_through()
{
    LowPass low_pass;
    assert(low_pass.init({0.0004F, 0.001F}));
    for (const float input : {1.0F, -3.7F, 1000.25F, 0.0F, 1.0e-6F})
    {
        float values[2]{input, -input};
        low_pass.filter(values);
        assert(values[0] == input && values[1] == -input);
    }
}

void snapshot()
{
    LowPass original;
    assert(original.init({0.5F, 0.0005F}));
    prime(original, 1.0F, 2.0F);
    float values[2]{1.3F, 1.9F};
    original.filter(values);

    LowPass resumed;
    assert(!resumed.set_internal_state(original.get_internal_state())); // 还没 init
    assert(resumed.init({0.5F, 0.0005F}));
    assert(resumed.set_internal_state(original.get_internal_state()));
    for (std::uint32_t index = 0U; index < 1000U; ++index)
    {
        float first[2]{static_cast<float>(index) * 0.01F, 0.3F};
        float second[2]{first[0], first[1]};
        original.filter(first);
        resumed.filter(second);
        assert(first[0] == second[0] && first[1] == second[1]);
    }

    LowPass other; // 时间常数不同：拒绝
    assert(other.init({0.501F, 0.0005F}));
    assert(!other.set_internal_state(original.get_internal_state()));
}

void invalid_config()
{
    LowPass low_pass;
    assert(!low_pass.init({0.0F, 0.001F}));
    assert(!low_pass.init({1.0F, -0.001F}));
    assert(!low_pass.init({std::numeric_limits<float>::quiet_NaN(), 0.001F}));
    assert(!low_pass.is_initialized());
}

} // namespace

int main()
{
    matches_reference(3.0F, 1.0F / 1600.0F); // VQF 的加速度计低通
    matches_reference(0.5F, 1.0F / 2000.0F); // VQF 的静止判定低通
    no_dead_band();
    priming_averages();
    pass_through();
    snapshot();
    invalid_config();
    return 0;
}
