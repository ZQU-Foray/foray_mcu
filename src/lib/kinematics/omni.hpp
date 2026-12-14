#ifndef LIB_KINEMATICS_OMNI_HPP
#define LIB_KINEMATICS_OMNI_HPP

#include "lib/kinematics/kinematics.hpp"

#include <array>
#include <cstddef>

namespace kinematics
{

/** 一个全向轮的安装：接地点位置（车体系：x 向前、y 向左，m）与滚动正方向（rad，车体系，逆时针为正）。 */
struct OmniWheel
{
    float x;
    float y;
    float direction_rad; // 轮子正转时，轮心朝哪个方向走
};

/**
 * @brief 四全向轮底盘的运动学：底盘速度 ↔ 四个轮子的线速度。
 *
 * - 轮子只约束滚动方向，垂直方向靠辊子自由滑动：轮速 = 接地点速度在滚动方向上的投影。
 *   布置角不限，45° 布置只是 direction_rad 取 ±45°、±135°。
 * - 逆解超速时四个轮子等比缩放，合速度的方向不变。
 * - 正解是最小二乘（四个方程、三个未知量），系数在 init() 里算好。
 * - 纯计算、无堆分配、不读时间；单位 SI；轮子顺序由 `Config` 的数组顺序决定。
 *
 * @note 轮速是轮子线速度；调用方按 `轮角速度 = 线速度 / 轮半径` 换成关节 rad/s（关节是轮侧）。
 */
class Omni final
{
  public:
    static constexpr std::size_t WHEEL_COUNT{4U};

    struct Config
    {
        std::array<OmniWheel, WHEEL_COUNT> wheels{};
        float maximum_wheel_speed_mps{0.0F}; // 单个轮子的线速度上限
    };

    /** @return 参数非有限、上限不为正，或布置退化（三个自由度定不下来，如四个轮子同向）时 false。 */
    [[nodiscard]] bool init(const Config &config) noexcept;

    /** @brief 逆解。未初始化或输入非有限时返回 false，输出不改。 */
    [[nodiscard]] bool inverse(const ChassisVelocity &velocity,
                               std::array<float, WHEEL_COUNT> &wheel_speed_mps) const noexcept;

    /** @brief 正解。未初始化或输入非有限时返回 false，输出不改。 */
    [[nodiscard]] bool forward(const std::array<float, WHEEL_COUNT> &wheel_speed_mps,
                               ChassisVelocity &velocity) const noexcept;

  private:
    /** 一个轮子对 vx、vy、wz 的系数；逆解用投影系数，正解用伪逆的一列。 */
    struct Coefficients
    {
        float vx;
        float vy;
        float wz;
    };

    std::array<Coefficients, WHEEL_COUNT> projection_{};
    std::array<Coefficients, WHEEL_COUNT> inverse_{};
    float maximum_wheel_speed_mps_{0.0F};
    bool initialized_{false};
};

} // namespace kinematics

#endif // LIB_KINEMATICS_OMNI_HPP
