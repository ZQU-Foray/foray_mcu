#ifndef TEST_HOST_UNIT_CHASSIS_VEHICLE_SIM_HPP
#define TEST_HOST_UNIT_CHASSIS_VEHICLE_SIM_HPP

// 车体仿真：四个舵轮、线性"轮胎"与刚体三自由度，只给底盘整车模式的宿主测试用。
// 用 double（测试不开 -Wdouble-promotion），与关节交换时转回 float。
// 参数是步兵底盘的量级（不是实测值），方程见 advance()；显式欧拉，10 个子步 / ms（最快的模态约 0.7 ms）。

#include <array>
#include <cmath>
#include <cstddef>

namespace vehicle_sim
{

struct Plant
{
    // 模型参数
    static constexpr double MASS{18.0};                                    // kg
    static constexpr double INERTIA_Z{0.5};                                // kg·m²
    static constexpr std::array<double, 4> MODULE_X{0.2, -0.2, -0.2, 0.2}; // 车体系，m
    static constexpr std::array<double, 4> MODULE_Y{0.2, 0.2, -0.2, -0.2};
    static constexpr double WHEEL_RADIUS{0.06};            // m
    static constexpr double WHEEL_INERTIA{0.003};          // kg·m²，含转子折算
    static constexpr double WHEEL_DAMPING{0.01};           // N·m·s
    static constexpr double STEER_INERTIA{0.003};          // kg·m²
    static constexpr double STEER_DAMPING{0.02};           // N·m·s
    static constexpr double STEER_FRICTION{0.1};           // N·m，库仑摩擦
    static constexpr double STEER_FRICTION_RATE{0.05};     // 摩擦的平滑速度，rad/s
    static constexpr double LONGITUDINAL_STIFFNESS{600.0}; // N·s/m
    static constexpr double LATERAL_STIFFNESS{1500.0};     // N·s/m
    static constexpr int SUBSTEPS{10};

    // 车体（世界系位置与姿态、车体系速度）
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
    double yaw{0.0};
    double x{0.0};
    double y{0.0};
    // 四个模块
    std::array<double, 4> wheel_rate{}; // rad/s
    std::array<double, 4> wheel_angle{};
    std::array<double, 4> steer_angle{}; // rad
    std::array<double, 4> steer_rate{};
    std::array<double, 4> steer_disturbance{}; // N·m，场景 hold 用
    double steer_offset{0.0};                  // 只加在交给关节的位置上，场景 wrap 用

    /** 走一个控制周期：轮力矩与舵力矩（N·m）作用 dt 秒。 */
    void advance(const std::array<double, 4> &wheel_torque, const std::array<double, 4> &steer_torque, double dt)
    {
        const double step = dt / static_cast<double>(SUBSTEPS);
        for (int substep = 0; substep < SUBSTEPS; ++substep)
        {
            // 先用当前状态算出全部导数
            std::array<double, 4> wheel_acceleration{};
            std::array<double, 4> steer_acceleration{};
            double force_x = 0.0;
            double force_y = 0.0;
            double moment_z = 0.0;
            for (std::size_t index = 0U; index < 4U; ++index)
            {
                const double delta = steer_angle[index];
                const double ux = std::cos(delta);
                const double uy = std::sin(delta);
                const double nx = -std::sin(delta);
                const double ny = std::cos(delta);
                const double contact_x = vx - wz * MODULE_Y[index];
                const double contact_y = vy + wz * MODULE_X[index];
                const double longitudinal = WHEEL_RADIUS * wheel_rate[index] - (contact_x * ux + contact_y * uy);
                const double lateral = contact_x * nx + contact_y * ny;
                const double wheel_force = LONGITUDINAL_STIFFNESS * longitudinal;
                const double lateral_force = -LATERAL_STIFFNESS * lateral;
                const double module_x = wheel_force * ux + lateral_force * nx;
                const double module_y = wheel_force * uy + lateral_force * ny;
                force_x += module_x;
                force_y += module_y;
                moment_z += MODULE_X[index] * module_y - MODULE_Y[index] * module_x;
                wheel_acceleration[index] =
                    (wheel_torque[index] - WHEEL_DAMPING * wheel_rate[index] - WHEEL_RADIUS * wheel_force) /
                    WHEEL_INERTIA;
                steer_acceleration[index] =
                    (steer_torque[index] + steer_disturbance[index] - STEER_DAMPING * steer_rate[index] -
                     STEER_FRICTION * std::tanh(steer_rate[index] / STEER_FRICTION_RATE)) /
                    STEER_INERTIA;
            }
            const double acceleration_x = force_x / MASS + wz * vy;
            const double acceleration_y = force_y / MASS - wz * vx;
            const double acceleration_wz = moment_z / INERTIA_Z;

            // 再一起更新（世界系用更新前的速度与姿态）
            const double old_vx = vx;
            const double old_vy = vy;
            const double old_wz = wz;
            const double old_yaw = yaw;
            for (std::size_t index = 0U; index < 4U; ++index)
            {
                wheel_rate[index] += wheel_acceleration[index] * step;
                wheel_angle[index] += wheel_rate[index] * step;
                steer_rate[index] += steer_acceleration[index] * step;
                steer_angle[index] += steer_rate[index] * step;
            }
            vx = old_vx + acceleration_x * step;
            vy = old_vy + acceleration_y * step;
            wz = old_wz + acceleration_wz * step;
            yaw = old_yaw + old_wz * step;
            x += (old_vx * std::cos(old_yaw) - old_vy * std::sin(old_yaw)) * step;
            y += (old_vx * std::sin(old_yaw) + old_vy * std::cos(old_yaw)) * step;
        }
    }

    [[nodiscard]] float wheel_position(std::size_t index) const
    {
        return static_cast<float>(wheel_angle[index]);
    }

    [[nodiscard]] float wheel_velocity(std::size_t index) const
    {
        return static_cast<float>(wheel_rate[index]);
    }

    [[nodiscard]] float steer_position(std::size_t index) const
    {
        return static_cast<float>(steer_angle[index] + steer_offset);
    }

    [[nodiscard]] float steer_velocity(std::size_t index) const
    {
        return static_cast<float>(steer_rate[index]);
    }
};

} // namespace vehicle_sim

#endif // TEST_HOST_UNIT_CHASSIS_VEHICLE_SIM_HPP
