#include "lib/kinematics/omni.hpp"

#include <cmath>

namespace kinematics
{

namespace
{

constexpr float MINIMUM_DETERMINANT{1.0e-6F};

bool finite(const ChassisVelocity &velocity) noexcept
{
    return std::isfinite(velocity.vx) && std::isfinite(velocity.vy) && std::isfinite(velocity.wz);
}

} // namespace

bool Omni::init(const Config &config) noexcept
{
    initialized_ = false;
    if (!std::isfinite(config.maximum_wheel_speed_mps) || config.maximum_wheel_speed_mps <= 0.0F)
    {
        return false;
    }

    // 投影系数 J 的一行：[cosφ, sinφ, x·sinφ − y·cosφ]；同时累加法方程 N = JᵀJ（对称，存上三角）
    std::array<Coefficients, WHEEL_COUNT> projection{};
    float xx = 0.0F;
    float xy = 0.0F;
    float xw = 0.0F;
    float yy = 0.0F;
    float yw = 0.0F;
    float ww = 0.0F;
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        const OmniWheel &wheel = config.wheels[index];
        if (!std::isfinite(wheel.x) || !std::isfinite(wheel.y) || !std::isfinite(wheel.direction_rad))
        {
            return false;
        }
        const float cosine = std::cos(wheel.direction_rad);
        const float sine = std::sin(wheel.direction_rad);
        const Coefficients row{cosine, sine, wheel.x * sine - wheel.y * cosine};
        projection[index] = row;
        xx += row.vx * row.vx;
        xy += row.vx * row.vy;
        xw += row.vx * row.wz;
        yy += row.vy * row.vy;
        yw += row.vy * row.wz;
        ww += row.wz * row.wz;
    }

    // N 的伴随矩阵（对称）与行列式；正解系数 = N⁻¹·Jᵀ
    const float adjugate_xx = yy * ww - yw * yw;
    const float adjugate_xy = xw * yw - xy * ww;
    const float adjugate_xw = xy * yw - xw * yy;
    const float adjugate_yy = xx * ww - xw * xw;
    const float adjugate_yw = xy * xw - xx * yw;
    const float adjugate_ww = xx * yy - xy * xy;
    const float determinant = xx * adjugate_xx + xy * adjugate_xy + xw * adjugate_xw;
    if (!std::isfinite(determinant) || determinant <= MINIMUM_DETERMINANT)
    {
        return false;
    }
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        const Coefficients &row = projection[index];
        inverse_[index] =
            Coefficients{(adjugate_xx * row.vx + adjugate_xy * row.vy + adjugate_xw * row.wz) / determinant,
                         (adjugate_xy * row.vx + adjugate_yy * row.vy + adjugate_yw * row.wz) / determinant,
                         (adjugate_xw * row.vx + adjugate_yw * row.vy + adjugate_ww * row.wz) / determinant};
    }
    projection_ = projection;
    maximum_wheel_speed_mps_ = config.maximum_wheel_speed_mps;
    initialized_ = true;
    return true;
}

bool Omni::inverse(const ChassisVelocity &velocity, std::array<float, WHEEL_COUNT> &wheel_speed_mps) const noexcept
{
    if (!initialized_ || !finite(velocity))
    {
        return false;
    }
    std::array<float, WHEEL_COUNT> result{};
    float maximum_speed = 0.0F;
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        const Coefficients &row = projection_[index];
        result[index] = row.vx * velocity.vx + row.vy * velocity.vy + row.wz * velocity.wz;
        if (!std::isfinite(result[index]))
        {
            return false;
        }
        maximum_speed = std::fmax(maximum_speed, std::fabs(result[index]));
    }
    if (maximum_speed > maximum_wheel_speed_mps_)
    {
        const float scale = maximum_wheel_speed_mps_ / maximum_speed;
        for (float &speed : result)
        {
            speed *= scale;
        }
    }
    wheel_speed_mps = result;
    return true;
}

bool Omni::forward(const std::array<float, WHEEL_COUNT> &wheel_speed_mps, ChassisVelocity &velocity) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    ChassisVelocity result{};
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        result.vx += inverse_[index].vx * wheel_speed_mps[index];
        result.vy += inverse_[index].vy * wheel_speed_mps[index];
        result.wz += inverse_[index].wz * wheel_speed_mps[index];
    }
    if (!finite(result))
    {
        return false;
    }
    velocity = result;
    return true;
}

} // namespace kinematics
