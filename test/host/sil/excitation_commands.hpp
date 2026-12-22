#ifndef TEST_HOST_SIL_EXCITATION_COMMANDS_HPP
#define TEST_HOST_SIL_EXCITATION_COMMANDS_HPP

// 两个整车软件在环共用的单关节激励与录制命令，对应板上由调试器写 excitation_ 与 capture_：
//   excite limp 关节 波形 幅度 周期 来回数 角速度上限 行程上限 → ok
//   excitation → 结果 起点 峰值角速度 峰值行程
//   capture 条数 → ok
//   samples → 条数 每条的字数，然后逐条按 CaptureSample 的顺序（前三个是整数，其余是浮点）
//   retune 关节 惯量修正系数 库仑摩擦 → ok       同调试器改 parameters_（LQR + ESO 的两项）
#include "gimbal/joint_excitation.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace sil
{

/** 认得就处理并回答，返回 true。 */
template <typename GimbalType>
bool handle_excitation(const char *line, GimbalType &gimbal)
{
    using Sample = typename GimbalType::CaptureSample;
    constexpr std::size_t WORDS{sizeof(Sample) / 4U};
    if (std::strncmp(line, "excite ", 7U) == 0)
    {
        gimbal::JointExcitation::Command c{};
        const int fields = std::sscanf(line + 7,
                                       "%u %u %u %f %f %u %f %f",
                                       &c.limp,
                                       &c.joint,
                                       &c.waveform,
                                       &c.amplitude,
                                       &c.period_s,
                                       &c.cycles,
                                       &c.abort_rate,
                                       &c.abort_travel);
        if (fields == 8)
        {
            gimbal.excitation().request(c);
        }
        std::printf(fields == 8 ? "ok\n" : "error excite 需要 8 个数\n");
    }
    else if (std::strncmp(line, "excitation", 10U) == 0)
    {
        const gimbal::JointExcitation::Report &r = gimbal.excitation().report();
        std::printf("%u %.7g %.7g %.7g\n",
                    static_cast<unsigned>(r.result),
                    static_cast<double>(r.start_rad),
                    static_cast<double>(r.peak_rate),
                    static_cast<double>(r.peak_travel));
    }
    else if (std::strncmp(line, "capture ", 8U) == 0)
    {
        unsigned count = 0U;
        const bool valid = std::sscanf(line + 8, "%u", &count) == 1;
        gimbal.capture().request(count, 1U);
        std::printf(valid ? "ok\n" : "error capture 需要条数\n");
    }
    else if (std::strncmp(line, "samples", 7U) == 0)
    {
        const std::uint32_t count = gimbal.capture().control().count;
        std::printf("%u %zu", static_cast<unsigned>(count), WORDS);
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            std::array<std::uint32_t, WORDS> words{};
            std::memcpy(words.data(), &gimbal.capture().buffer()[index], sizeof(Sample));
            for (std::size_t word = 0U; word < WORDS; ++word)
            {
                float value = 0.0F;
                std::memcpy(&value, &words[word], sizeof(value));
                if (word < 3U)
                {
                    std::printf(" %u", static_cast<unsigned>(words[word]));
                }
                else
                {
                    std::printf(" %.7g", static_cast<double>(value));
                }
            }
        }
        std::printf("\n");
    }
    else if (std::strncmp(line, "retune ", 7U) == 0)
    {
        unsigned joint = 0U;
        float scale = 0.0F;
        float friction = 0.0F;
        const bool valid =
            std::sscanf(line + 7, "%u %f %f", &joint, &scale, &friction) == 3 && joint < GimbalType::JOINT_COUNT;
        if (valid)
        {
            typename GimbalType::Tunable tunable{};
            std::memcpy(&tunable, gimbal.parameters().view().pending, sizeof(tunable));
            tunable.lqr[joint].inertia_scale = scale;
            tunable.lqr[joint].friction_newton_meter = friction;
            gimbal.parameters().request(tunable);
        }
        std::printf(valid ? "ok\n" : "error retune 需要 3 个数\n");
    }
    else
    {
        return false;
    }
    std::fflush(stdout);
    return true;
}

} // namespace sil

#endif // TEST_HOST_SIL_EXCITATION_COMMANDS_HPP
