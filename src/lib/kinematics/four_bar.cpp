#include "lib/kinematics/four_bar.hpp"

#include <cmath>

namespace kinematics
{

namespace
{

constexpr float PI{3.14159265359F};
constexpr float TWO_PI{6.28318530718F};

float wrap(float angle) noexcept
{
    float value = std::fmod(angle + PI, TWO_PI);
    if (value <= 0.0F)
    {
        value += TWO_PI;
    }
    return value - PI;
}

bool is_sign(float value) noexcept
{
    return value == 1.0F || value == -1.0F;
}

float cross(PlanarPoint first, PlanarPoint second) noexcept
{
    return first.x * second.y - first.y * second.x;
}

PlanarPoint difference(PlanarPoint first, PlanarPoint second) noexcept
{
    return PlanarPoint{first.x - second.x, first.y - second.y};
}

/** 圆心 p、半径 rp 与圆心 q、半径 rq 的交点，branch 选边；无交点返回 false。 */
bool intersect(PlanarPoint p, float rp, PlanarPoint q, float rq, float branch, PlanarPoint &result) noexcept
{
    const PlanarPoint delta = difference(q, p);
    const float distance = std::sqrt(delta.x * delta.x + delta.y * delta.y);
    if (!(distance > 0.0F) || distance > rp + rq || distance < std::fabs(rp - rq))
    {
        return false;
    }
    const float along = (rp * rp - rq * rq + distance * distance) / (2.0F * distance);
    const float height = std::sqrt(std::fmax(rp * rp - along * along, 0.0F));
    const PlanarPoint unit{delta.x / distance, delta.y / distance};
    result =
        PlanarPoint{p.x + along * unit.x - branch * height * unit.y, p.y + along * unit.y + branch * height * unit.x};
    return true;
}

} // namespace

bool FourBar::init(const Config &config) noexcept
{
    initialized_ = false;
    const float values[] = {config.input_pivot.x,
                            config.input_pivot.y,
                            config.output_pivot.x,
                            config.output_pivot.y,
                            config.input_length_m,
                            config.coupler_length_m,
                            config.output_length_m,
                            config.input_zero_rad,
                            config.output_zero_rad,
                            config.minimum_transmission_rad};
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            return false;
        }
    }
    if (!(config.input_length_m > 0.0F) || !(config.coupler_length_m > 0.0F) || !(config.output_length_m > 0.0F))
    {
        return false;
    }
    const PlanarPoint ground = difference(config.output_pivot, config.input_pivot);
    if (!(std::sqrt(ground.x * ground.x + ground.y * ground.y) > 0.0F))
    {
        return false;
    }
    if (!is_sign(config.input_sign) || !is_sign(config.output_sign) || !is_sign(config.output_branch) ||
        !is_sign(config.input_branch))
    {
        return false;
    }
    if (config.minimum_transmission_rad < 0.0F || config.minimum_transmission_rad >= 0.5F * PI)
    {
        return false;
    }
    config_ = config;
    minimum_sine_ = std::sin(config.minimum_transmission_rad);
    initialized_ = true;
    return true;
}

bool FourBar::output(float input_rad, float &output_rad, float &ratio) const noexcept
{
    if (!initialized_ || !std::isfinite(input_rad))
    {
        return false;
    }
    const float input_angle = config_.input_zero_rad + config_.input_sign * input_rad;
    const PlanarPoint crank{config_.input_length_m * std::cos(input_angle),
                            config_.input_length_m * std::sin(input_angle)};
    const PlanarPoint a{config_.input_pivot.x + crank.x, config_.input_pivot.y + crank.y};
    PlanarPoint b{};
    if (!intersect(
            a, config_.coupler_length_m, config_.output_pivot, config_.output_length_m, config_.output_branch, b))
    {
        return false;
    }
    const PlanarPoint rocker = difference(b, config_.output_pivot);
    const PlanarPoint coupler = difference(b, a);
    const float denominator = cross(rocker, coupler);
    if (std::fabs(denominator) < minimum_sine_ * config_.output_length_m * config_.coupler_length_m)
    {
        return false;
    }
    output_rad = wrap(config_.output_sign * (std::atan2(rocker.y, rocker.x) - config_.output_zero_rad));
    ratio = config_.input_sign * config_.output_sign * cross(crank, coupler) / denominator;
    return true;
}

bool FourBar::input(float output_rad, float &input_rad, float &ratio) const noexcept
{
    if (!initialized_ || !std::isfinite(output_rad))
    {
        return false;
    }
    const float output_angle = config_.output_zero_rad + config_.output_sign * output_rad;
    const PlanarPoint rocker{config_.output_length_m * std::cos(output_angle),
                             config_.output_length_m * std::sin(output_angle)};
    const PlanarPoint b{config_.output_pivot.x + rocker.x, config_.output_pivot.y + rocker.y};
    PlanarPoint a{};
    if (!intersect(b, config_.coupler_length_m, config_.input_pivot, config_.input_length_m, config_.input_branch, a))
    {
        return false;
    }
    const PlanarPoint crank = difference(a, config_.input_pivot);
    const PlanarPoint coupler = difference(b, a);
    const float numerator = cross(crank, coupler);
    if (std::fabs(numerator) < minimum_sine_ * config_.input_length_m * config_.coupler_length_m)
    {
        return false;
    }
    const float denominator = cross(rocker, coupler);
    if (std::fabs(denominator) < minimum_sine_ * config_.output_length_m * config_.coupler_length_m)
    {
        return false;
    }
    input_rad = wrap(config_.input_sign * (std::atan2(crank.y, crank.x) - config_.input_zero_rad));
    ratio = config_.input_sign * config_.output_sign * numerator / denominator;
    return true;
}

} // namespace kinematics
