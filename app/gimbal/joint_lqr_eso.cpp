#include "gimbal/joint_lqr_eso.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace gimbal
{

namespace
{

constexpr float DESIGN_DT_SECONDS{0.001F};
constexpr float MAXIMUM_DT_SECONDS{0.1F};

bool finite_positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

bool finite_non_negative(float value) noexcept
{
    return std::isfinite(value) && value >= 0.0F;
}

estimate::Eso<1>::Parameters observer(const JointLqrEso::Parameters &parameters) noexcept
{
    // 输入已经按加速度给（b₀·τ），ESO 自己的 b₀ 取 1
    return estimate::Eso<1>::Parameters{parameters.observer_bandwidth, 1.0F, DESIGN_DT_SECONDS};
}

} // namespace

bool JointLqrEso::valid(const Parameters &parameters) noexcept
{
    estimate::Eso<1> trial{};
    return finite_positive(parameters.angle_gain) && finite_positive(parameters.rate_gain) &&
           finite_positive(parameters.maximum_rate) && finite_positive(parameters.inertia_scale) &&
           finite_non_negative(parameters.compensation_gain) && parameters.compensation_gain <= 1.0F &&
           finite_non_negative(parameters.compensation_limit) &&
           finite_non_negative(parameters.friction_newton_meter) && finite_positive(parameters.friction_speed) &&
           trial.init(observer(parameters));
}

bool JointLqrEso::init(const Parameters &parameters) noexcept
{
    initialized_ = false;
    if (!valid(parameters) || !eso_.init(observer(parameters)))
    {
        return false;
    }
    parameters_ = parameters;
    reset();
    initialized_ = true;
    return true;
}

void JointLqrEso::reset() noexcept
{
    eso_.reset();
    input_gain_ = 0.0F;
    friction_ = 0.0F;
    input_ = 0.0F;
    input_gain_applied_ = 0.0F;
}

bool JointLqrEso::retune(const Parameters &parameters) noexcept
{
    if (!initialized_ || !valid(parameters) || !eso_.init(observer(parameters)))
    {
        return false;
    }
    parameters_ = parameters;
    return true;
}

JointLqrEso::Output
JointLqrEso::update(const Measurement &measurement, const Reference &reference, float inertia, float dt) noexcept
{
    Output output{};
    if (!initialized_ || !std::isfinite(measurement.angle) || !std::isfinite(measurement.rate) ||
        !std::isfinite(reference.angle) || !std::isfinite(reference.rate) || !std::isfinite(reference.acceleration) ||
        !finite_positive(inertia))
    {
        return output;
    }
    const float period = (dt > 0.0F && dt <= MAXIMUM_DT_SECONDS) ? dt : DESIGN_DT_SECONDS;
    // ESO 的输入是上一拍实际施加的加速度 b₀·τ：用上一拍的 b₀（姿态在变，b₀ 跟着变）
    if (!eso_.update(measurement.rate, input_gain_applied_ * input_, period))
    {
        return output;
    }
    const Parameters &p = parameters_;
    const float gain = 1.0F / (p.inertia_scale * inertia);
    const float rate_target =
        math::limit(p.angle_gain / p.rate_gain * (reference.angle - measurement.angle) + reference.rate,
                    -p.maximum_rate,
                    p.maximum_rate);
    const float acceleration = p.rate_gain * (rate_target - eso_.state(0U)) + reference.acceleration;
    const float compensation =
        math::limit(p.compensation_gain * eso_.disturbance() / gain, -p.compensation_limit, p.compensation_limit);
    const float friction = p.friction_newton_meter * std::tanh(reference.rate / p.friction_speed);
    input_gain_ = gain;
    friction_ = friction;
    output.torque = acceleration / gain - compensation + friction;
    output.diagnostics.compensation_newton_meter = -compensation;
    output.diagnostics.rate_target = rate_target;
    return output;
}

void JointLqrEso::apply(float torque) noexcept
{
    if (!std::isfinite(torque))
    {
        return;
    }
    input_ = torque - friction_;
    input_gain_applied_ = input_gain_;
}

} // namespace gimbal
