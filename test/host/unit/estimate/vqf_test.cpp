// estimate::Vqf：已知真值的合成轨迹（带零偏、噪声与量化）下的倾角、航向与零偏，静止判定，
// 快照续算，参数检查。陀螺、加速度计按真实的两个采样率交错喂入。
#include "lib/estimate/vqf.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <random>

namespace
{

constexpr double PI{3.14159265358979323846};
constexpr double GRAVITY{9.80665};
constexpr double ACCEL_RATE_HZ{1600.0};
constexpr double GYRO_LSB{2000.0 / 32768.0 * PI / 180.0}; // BMI088 ±2000 dps，rad/s
constexpr double ACCEL_LSB{6.0 * GRAVITY / 32768.0};      // BMI088 ±6 g，m/s²
constexpr double GYRO_NOISE_LSB{5.0};
constexpr double ACCEL_NOISE{0.03};                  // m/s²
constexpr double BIAS_DEGREES[3]{0.02, -0.32, 0.12}; // 真实零偏，deg/s

struct Rotation
{
    double w;
    double x;
    double y;
    double z;
};

Rotation multiply(const Rotation &a, const Rotation &b)
{
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Rotation inverse(const Rotation &a)
{
    return {a.w, -a.x, -a.y, -a.z};
}

/** 姿态真值：静止时是固定倾角；运动时 10 s 后开始像云台一样摆。 */
Rotation truth(double t, bool moving)
{
    const double scale = moving ? std::clamp((t - 10.0) / 5.0, 0.0, 1.0) : 0.0;
    const double yaw = scale * (1.2 * std::sin(2.0 * PI * 0.4 * t) + 0.3 * std::sin(2.0 * PI * 2.1 * t));
    const double pitch = 0.1 + scale * 0.35 * std::sin(2.0 * PI * 0.7 * t);
    const double roll = 0.05 + scale * 0.08 * std::sin(2.0 * PI * 1.3 * t);
    const Rotation about_z{std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)};
    const Rotation about_y{std::cos(pitch / 2.0), 0.0, std::sin(pitch / 2.0), 0.0};
    const Rotation about_x{std::cos(roll / 2.0), std::sin(roll / 2.0), 0.0, 0.0};
    return multiply(multiply(about_z, about_y), about_x);
}

/** 按时间先后把两路样本喂给滤波器。 */
class Simulation
{
  public:
    Simulation(double gyro_rate_hz, bool moving)
        : gyro_rate_hz_{gyro_rate_hz}, moving_{moving}, previous_{truth(0.0, moving)}
    {
    }

    void run_until(estimate::Vqf &vqf, double end_seconds)
    {
        while (time() < end_seconds)
        {
            if (static_cast<double>(gyro_index_) / gyro_rate_hz_ <= static_cast<double>(accel_index_) / ACCEL_RATE_HZ)
            {
                vqf.update_gyroscope(gyroscope());
            }
            else
            {
                vqf.update_accelerometer(accelerometer());
            }
        }
    }

    [[nodiscard]] double time() const
    {
        return static_cast<double>(gyro_index_ - 1U) / gyro_rate_hz_;
    }

    /** 估计与真值之差：倾角与航向，degree。 */
    void error(const estimate::Vqf &vqf, double &tilt, double &heading) const
    {
        const math::Quaternion q = vqf.get_quaternion();
        const Rotation estimated{
            static_cast<double>(q.w), static_cast<double>(q.x), static_cast<double>(q.y), static_cast<double>(q.z)};
        const Rotation difference = multiply(estimated, inverse(previous_));
        tilt = 2.0 * std::asin(std::min(1.0, std::hypot(difference.x, difference.y))) * 180.0 / PI;
        heading = std::remainder(2.0 * std::atan2(difference.z, difference.w), 2.0 * PI) * 180.0 / PI;
    }

  private:
    /** 一个采样周期内的平均角速度，加零偏、噪声与量化。 */
    math::Vector3 gyroscope()
    {
        const Rotation current = truth(static_cast<double>(gyro_index_) / gyro_rate_hz_, moving_);
        ++gyro_index_;
        const Rotation step = multiply(inverse(previous_), current);
        previous_ = current;
        const double sine = std::sqrt(step.x * step.x + step.y * step.y + step.z * step.z);
        const double scale = (sine > 1.0e-15 ? 2.0 * std::atan2(sine, step.w) / sine : 2.0) * gyro_rate_hz_;
        const auto sample = [this](double rate, double bias_degrees)
        {
            const double counts = (rate + bias_degrees * PI / 180.0) / GYRO_LSB + GYRO_NOISE_LSB * noise_(generator_);
            return static_cast<float>(std::round(counts) * GYRO_LSB);
        };
        const float x = sample(step.x * scale, BIAS_DEGREES[0]);
        const float y = sample(step.y * scale, BIAS_DEGREES[1]);
        const float z = sample(step.z * scale, BIAS_DEGREES[2]);
        return {x, y, z};
    }

    math::Vector3 accelerometer()
    {
        const Rotation current = truth(static_cast<double>(accel_index_) / ACCEL_RATE_HZ, moving_);
        ++accel_index_;
        const Rotation body = multiply(multiply(inverse(current), Rotation{0.0, 0.0, 0.0, GRAVITY}), current);
        const auto sample = [this](double value)
        { return static_cast<float>(std::round((value + ACCEL_NOISE * noise_(generator_)) / ACCEL_LSB) * ACCEL_LSB); };
        const float x = sample(body.x);
        const float y = sample(body.y);
        const float z = sample(body.z);
        return {x, y, z};
    }

    double gyro_rate_hz_;
    bool moving_;
    Rotation previous_; // 最近一个陀螺样本时刻的真值
    std::uint32_t gyro_index_{1U};
    std::uint32_t accel_index_{1U};
    std::mt19937 generator_{7U};
    std::normal_distribution<double> noise_{0.0, 1.0};
};

void init(estimate::Vqf &vqf, double gyro_rate_hz)
{
    assert(vqf.init({}, static_cast<float>(1.0 / gyro_rate_hz), static_cast<float>(1.0 / ACCEL_RATE_HZ)));
}

/** 5 分钟：第 1 分钟收敛，之后倾角始终很小，航向漂移有界，零偏估计接近真值。 */
void tracks_truth(double gyro_rate_hz, bool moving)
{
    estimate::Vqf vqf;
    init(vqf, gyro_rate_hz);
    Simulation simulation{gyro_rate_hz, moving};
    simulation.run_until(vqf, 60.0);
    double tilt = 0.0;
    double heading_start = 0.0;
    simulation.error(vqf, tilt, heading_start);
    double heading = 0.0;
    for (double t = 60.0; t < 300.0; t += 0.1)
    {
        simulation.run_until(vqf, t);
        simulation.error(vqf, tilt, heading);
        assert(tilt < 0.1);
        assert(std::fabs(heading - heading_start) < 1.5);
    }
    const estimate::Vqf::State state = vqf.get_state();
    const float to_degrees = static_cast<float>(180.0 / PI);
    assert(state.valid && state.rest_detected == !moving);
    assert(std::fabs(state.gyro_bias_rad_per_sec.x * to_degrees - static_cast<float>(BIAS_DEGREES[0])) < 0.02F);
    assert(std::fabs(state.gyro_bias_rad_per_sec.y * to_degrees - static_cast<float>(BIAS_DEGREES[1])) < 0.02F);
    assert(std::fabs(state.gyro_bias_rad_per_sec.z * to_degrees - static_cast<float>(BIAS_DEGREES[2])) < 0.02F);
}

/** 从快照续算，逐位相同。 */
void snapshot()
{
    estimate::Vqf original;
    init(original, 1000.0);
    Simulation simulation{1000.0, true};
    simulation.run_until(original, 20.0);
    estimate::Vqf resumed;
    init(resumed, 1000.0);
    assert(resumed.set_internal_state(original.get_internal_state()));
    Simulation same = simulation;
    simulation.run_until(original, 25.0);
    same.run_until(resumed, 25.0);
    const math::Quaternion first = original.get_quaternion();
    const math::Quaternion second = resumed.get_quaternion();
    assert(first.w == second.w && first.x == second.x && first.y == second.y && first.z == second.z);

    estimate::Vqf other; // 采样率不同：拒绝
    init(other, 2000.0);
    assert(!other.set_internal_state(original.get_internal_state()));
}

void invalid_config()
{
    estimate::Vqf vqf;
    assert(!vqf.init({}, 0.0F, 0.001F));
    estimate::Vqf::Config config{};
    config.tau_acc_seconds = -1.0F;
    assert(!vqf.init(config, 0.001F, 0.001F));
    config = {};
    config.bias_sigma_motion_deg_per_sec = 10.0F; // 协方差的行列式超出单精度范围
    assert(!vqf.init(config, 0.001F, 0.000625F));
    assert(!vqf.is_initialized());
}

} // namespace

int main()
{
    for (const double gyro_rate_hz : {1000.0, 2000.0})
    {
        tracks_truth(gyro_rate_hz, false);
        tracks_truth(gyro_rate_hz, true);
    }
    snapshot();
    invalid_config();
    return 0;
}
