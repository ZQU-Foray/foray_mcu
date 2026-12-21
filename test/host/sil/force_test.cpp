// 合力分配的手算对照、不可达方向、带界解和误差修正。
#include "sil/force_control.hpp"
#include "sil/infantry_chassis_params.hpp"

#include <cassert>
#include <cmath>

namespace
{
// 用合力残差单独计算目标函数的梯度，验证混合上下界与未饱和轮的一阶最优条件。
void check_allocation()
{
    using namespace chassis;
    constexpr WheelValues LOWER{-10, -15, -20, -12}, UPPER{15, 8, 10, 18}, PREVIOUS{7, -8, 6, -2};
    constexpr float R = 0.2843F;
    for (int sample = 1; sample <= 300; ++sample)
    {
        const float a = static_cast<float>(sample) * 0.13F;
        Columns cols{};
        for (std::size_t i = 0; i < 4; ++i)
        {
            const float angle = a * static_cast<float>(i + 1);
            const float x = i == 0 || i == 3 ? 0.201F : -0.201F;
            const float y = i < 2 ? 0.201F : -0.201F;
            cols[i] = {std::cos(angle), std::sin(angle), x * std::sin(angle) - y * std::cos(angle)};
        }
        const Wrench request{43 * std::sin(a), 35 * std::cos(a), 12 * std::sin(3 * a)};
        WheelValues f{};
        assert(ForceAllocation::solve(cols, request, R, PREVIOUS, LOWER, UPPER, f));
        Wrench residual{-request[0], -request[1], -request[2]};
        for (std::size_t i = 0; i < 4; ++i)
        {
            for (std::size_t j = 0; j < 3; ++j)
            {
                residual[j] += cols[i][j] * f[i];
            }
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            const auto &c = cols[i];
            const float gradient = c[0] * residual[0] + c[1] * residual[1] + c[2] * residual[2] / (R * R) +
                                   0.001F * f[i] + 0.01F * (f[i] - PREVIOUS[i]);
            assert(LOWER[i] <= f[i] && f[i] <= UPPER[i]);
            assert(f[i] == LOWER[i] || gradient <= 0.001F);
            assert(f[i] == UPPER[i] || gradient >= -0.001F);
        }
    }
}
} // namespace

int main()
{
    check_allocation();
    using namespace chassis;
    const auto &drive = infantry_chassis::CHASSIS.tunable.drive;
    SwerveChassis::Report r{};
    r.phase = Phase::RUN;
    ForceControl controller;
    for (const auto group : {ForceGroup::A0, ForceGroup::B0, ForceGroup::A1, ForceGroup::B1})
    {
        assert(controller.init(group, drive));
        r.vehicle.command = {0.4F, 0, 0};
        r.axes[0].velocity_rad_per_second = 0;
        assert(controller.step(r, {}, 0));
        assert(controller.step(r, {}, 0));
        const auto &out = controller.output();
        for (float force : out.force)
        {
            assert(std::fabs(force - 21.76F * 3.0F * 0.4F / 4.0F) < 0.05F);
        }
        r.axes[0].velocity_rad_per_second = 15.0F;
        for (int tick = 0; tick < 30; ++tick)
        {
            assert(controller.step(r, {}, 0));
        }
        assert(controller.step(r, {}, 0));
        if (group == ForceGroup::A1 || group == ForceGroup::B1)
        {
            assert(out.correction[0] < 0);
        }
        else
        {
            assert(out.correction[0] == 0);
        }
        r.phase = Phase::DISABLED;
        assert(controller.step(r, {}, 0));
        assert(out.wheel[0] == 0 && out.steer[0] == 0);
        r.phase = Phase::RUN;
        r.vehicle.command = {0, 0.4F, 0};
        assert(controller.step(r, {}, 0));
        assert(controller.step(r, {}, 0));
        assert(out.request[1] > 20 && out.allocated[1] == 0 && !out.fallback);
        r.vehicle.command = {0.5F, 0, 0};
        assert(controller.step(r, {-10, 0, 0}, 0));
        assert(!out.fallback);
        for (float torque : out.forward)
        {
            assert(torque <= 2.46F && torque > 2.45F);
        }
    }
}
