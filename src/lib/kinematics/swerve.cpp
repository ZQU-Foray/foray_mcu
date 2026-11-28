#include "lib/kinematics/swerve.hpp"

#include <cmath>

namespace kinematics
{

namespace
{

constexpr float PI{3.14159265359F};
constexpr float TWO_PI{6.28318530718F};
constexpr float HALF_PI{1.57079632679F};
constexpr float MINIMUM_DETERMINANT{1.0e-6F};

bool modules_finite(const std::array<ModulePosition, Swerve::MODULE_COUNT> &modules) noexcept
{
    for (const ModulePosition &module : modules)
    {
        if (!std::isfinite(module.x) || !std::isfinite(module.y))
        {
            return false;
        }
    }
    return true;
}

} // namespace

bool Swerve::init(const Config &config) noexcept
{
    initialized_ = false;
    if (!std::isfinite(config.maximum_wheel_speed_mps) || config.maximum_wheel_speed_mps <= 0.0F ||
        !std::isfinite(config.standstill_speed_mps) || config.standstill_speed_mps < 0.0F ||
        config.standstill_speed_mps >= config.maximum_wheel_speed_mps)
    {
        return false;
    }
    if (!modules_finite(config.modules))
    {
        return false;
    }
    // 四个模块不能都重合，否则正解退化
    float sum_x = 0.0F;
    float sum_y = 0.0F;
    float sum_square = 0.0F;
    for (const ModulePosition &module : config.modules)
    {
        sum_x += module.x;
        sum_y += module.y;
        sum_square += module.x * module.x + module.y * module.y;
    }
    const float count = static_cast<float>(MODULE_COUNT);
    const float determinant = sum_square - (sum_x * sum_x + sum_y * sum_y) / count;
    if (!(determinant > MINIMUM_DETERMINANT))
    {
        return false;
    }
    config_ = config;
    initialized_ = true;
    return true;
}

bool Swerve::inverse(const ChassisVelocity &velocity,
                     const std::array<float, MODULE_COUNT> &current_steer_rad,
                     std::array<ModuleState, MODULE_COUNT> &modules) const noexcept
{
    if (!initialized_ || !std::isfinite(velocity.vx) || !std::isfinite(velocity.vy) || !std::isfinite(velocity.wz))
    {
        return false;
    }
    for (const float steer : current_steer_rad)
    {
        if (!std::isfinite(steer))
        {
            return false;
        }
    }

    std::array<ModuleState, MODULE_COUNT> result{};
    float maximum_speed = 0.0F;
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        const ModulePosition &position = config_.modules[index];
        const float module_x = velocity.vx - velocity.wz * position.y;
        const float module_y = velocity.vy + velocity.wz * position.x;
        const float speed = std::hypot(module_x, module_y);
        const float current = current_steer_rad[index];
        if (speed < config_.standstill_speed_mps)
        {
            result[index] = ModuleState{0.0F, current};
            continue;
        }
        // 取当前角附近的等价角；差超过 90° 时把轮子反过来转（舵角差减 90°、轮速取反）
        float delta = std::remainder(std::atan2(module_y, module_x) - current, TWO_PI);
        float wheel_speed = speed;
        if (std::fabs(delta) > HALF_PI)
        {
            delta = delta > 0.0F ? delta - PI : delta + PI;
            wheel_speed = -wheel_speed;
        }
        result[index] = ModuleState{wheel_speed, current + delta};
        maximum_speed = std::fmax(maximum_speed, std::fabs(wheel_speed));
    }

    if (maximum_speed > config_.maximum_wheel_speed_mps)
    {
        const float scale = config_.maximum_wheel_speed_mps / maximum_speed;
        for (ModuleState &module : result)
        {
            module.wheel_speed_mps *= scale;
        }
    }
    for (const ModuleState &module : result)
    {
        if (!std::isfinite(module.wheel_speed_mps) || !std::isfinite(module.steer_rad))
        {
            return false;
        }
    }
    modules = result;
    return true;
}

bool Swerve::forward(const std::array<ModuleState, MODULE_COUNT> &modules, ChassisVelocity &velocity) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    float sum_x = 0.0F;
    float sum_y = 0.0F;
    float sum_square = 0.0F;
    float sum_module_x = 0.0F;
    float sum_module_y = 0.0F;
    float sum_rotation = 0.0F;
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        const ModuleState &module = modules[index];
        if (!std::isfinite(module.wheel_speed_mps) || !std::isfinite(module.steer_rad))
        {
            return false;
        }
        const float module_x = module.wheel_speed_mps * std::cos(module.steer_rad);
        const float module_y = module.wheel_speed_mps * std::sin(module.steer_rad);
        const ModulePosition &position = config_.modules[index];
        sum_x += position.x;
        sum_y += position.y;
        sum_square += position.x * position.x + position.y * position.y;
        sum_module_x += module_x;
        sum_module_y += module_y;
        sum_rotation += -position.y * module_x + position.x * module_y;
    }
    const float count = static_cast<float>(MODULE_COUNT);
    const float denominator = sum_square - (sum_x * sum_x + sum_y * sum_y) / count;
    if (!(denominator > MINIMUM_DETERMINANT))
    {
        return false;
    }
    // 最小二乘的正规方程（三个未知量）：n·vx − Y·wz = Σvx，n·vy + X·wz = Σvy，
    // −Y·vx + X·vy + S·wz = Σ(−y·vx + x·vy)
    const float wz = (sum_rotation + (sum_y * sum_module_x - sum_x * sum_module_y) / count) / denominator;
    const float vx = (sum_module_x + sum_y * wz) / count;
    const float vy = (sum_module_y - sum_x * wz) / count;
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
    {
        return false;
    }
    velocity = ChassisVelocity{vx, vy, wz};
    return true;
}

} // namespace kinematics
