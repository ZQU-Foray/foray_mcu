#ifndef LIB_KINEMATICS_SWERVE_HPP
#define LIB_KINEMATICS_SWERVE_HPP

#include "lib/kinematics/kinematics.hpp"

#include <array>
#include <cstddef>

namespace kinematics
{

/** 一个舵轮的安装位置（车体系：x 向前、y 向左，m）。 */
struct ModulePosition
{
    float x;
    float y;
};

/** 一个舵轮的状态或目标：轮子线速度（m/s，沿舵向为正）与舵角（rad，车体系，逆时针为正）。 */
struct ModuleState
{
    float wheel_speed_mps;
    float steer_rad;
};

/**
 * @brief 四舵轮底盘的运动学：底盘速度 ↔ 四个模块的轮速与舵角。
 *
 * - 逆解：给定底盘速度（车体系，m/s、rad/s）与当前舵角，算每个模块的轮速与目标舵角。
 *   会做就近展开（目标取当前角附近的等价角，多圈连续角也适用）、±π 翻转换向
 *   （舵角差超过 90° 时把轮子反过来转）、零速保持当前舵角、超速等比缩放。
 * - 正解：四个模块的轮速与舵角 → 底盘速度（最小二乘，四个模块冗余一个方程）。
 * - 纯计算、无堆分配、不读时间；单位 SI；模块顺序由调用方与 `Config` 的数组顺序决定。
 *
 * @note 逆解输出的舵角是目标角，调用方按位置环跟随。舵向有机械限位时，翻转换向可能超出限位，
 *       调用方要自己检查；连续 360° 的舵向直接用。
 * @note 轮速是轮子线速度；调用方按 `轮角速度 = 线速度 / 轮半径` 换成关节 rad/s（关节是轮侧）。
 */
class Swerve final
{
  public:
    static constexpr std::size_t MODULE_COUNT{4U};

    struct Config
    {
        std::array<ModulePosition, MODULE_COUNT> modules{}; // 车体系坐标
        float maximum_wheel_speed_mps{0.0F};                // 单个轮子的线速度上限
        float standstill_speed_mps{0.02F};                  // 低于这个速度视为不动，保持当前舵角
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /**
     * @brief 逆解：底盘速度 → 四个模块的目标。
     * @param current_steer_rad 当前舵角（rad，连续角），用于就近展开与零速保持。
     * @param modules 输出：每个模块的轮速与目标舵角。
     * @return 参数无效、未初始化或结果非有限时 false，输出不改。
     */
    [[nodiscard]] bool inverse(const ChassisVelocity &velocity,
                               const std::array<float, MODULE_COUNT> &current_steer_rad,
                               std::array<ModuleState, MODULE_COUNT> &modules) const noexcept;

    /**
     * @brief 正解：四个模块的轮速与舵角 → 底盘速度（最小二乘）。
     * @return 参数无效、未初始化或模块位置退化时 false，输出不改。
     */
    [[nodiscard]] bool forward(const std::array<ModuleState, MODULE_COUNT> &modules,
                               ChassisVelocity &velocity) const noexcept;

    [[nodiscard]] const Config &config() const noexcept
    {
        return config_;
    }

    [[nodiscard]] bool is_initialized() const noexcept
    {
        return initialized_;
    }

  private:
    Config config_{};
    bool initialized_{false};
};

} // namespace kinematics

#endif // LIB_KINEMATICS_SWERVE_HPP
