#include "gimbal/stall_guard.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace gimbal
{

namespace
{

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

} // namespace

bool StallGuard::valid(const Parameters &parameters) noexcept
{
    return positive(parameters.torque_ratio) && parameters.torque_ratio <= 1.0F &&
           positive(parameters.rate_rad_per_second) && positive(parameters.error_rad) && positive(parameters.time_s);
}

bool StallGuard::pushing_into(const float target_rad) const noexcept
{
    return stalled_ && math::wrap_pi(target_rad - held_rad_) * direction_ > 0.0F;
}

void StallGuard::reset() noexcept
{
    stalled_ = false;
    elapsed_s_ = 0.0F;
}

StallGuard::Output StallGuard::update(const Parameters &parameters,
                                      const float dt,
                                      const float target_rad,
                                      const float target_rate,
                                      const float angle_rad,
                                      const float rate,
                                      const float last_torque,
                                      const float limit) noexcept
{
    if (stalled_)
    {
        // 目标往回退了才解除；还往卡住的方向推就停在卡住的位置
        if (math::wrap_pi(target_rad - held_rad_) * direction_ < 0.0F)
        {
            stalled_ = false;
            elapsed_s_ = 0.0F;
        }
        else
        {
            return Output{held_rad_, 0.0F, false};
        }
    }
    const float error = math::wrap_pi(target_rad - angle_rad);
    const bool pushing = std::fabs(last_torque) >= parameters.torque_ratio * limit && last_torque * error > 0.0F;
    const bool stuck =
        pushing && std::fabs(rate) <= parameters.rate_rad_per_second && std::fabs(error) > parameters.error_rad;
    elapsed_s_ = stuck ? elapsed_s_ + dt : 0.0F;
    if (elapsed_s_ >= parameters.time_s)
    {
        stalled_ = true;
        held_rad_ = angle_rad;
        direction_ = error > 0.0F ? 1.0F : -1.0F;
        elapsed_s_ = 0.0F;
        ++count_;
        return Output{held_rad_, 0.0F, true};
    }
    return Output{target_rad, target_rate, false};
}

} // namespace gimbal
