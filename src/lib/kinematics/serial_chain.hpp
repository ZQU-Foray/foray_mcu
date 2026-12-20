#ifndef LIB_KINEMATICS_SERIAL_CHAIN_HPP
#define LIB_KINEMATICS_SERIAL_CHAIN_HPP

#include "utils/math/matrix3.hpp"
#include "utils/math/vector3.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace kinematics
{

/** 3×3 单位阵。 */
inline constexpr math::Matrix3 IDENTITY_ROTATION{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};

/** 串联链的一个转动关节：q = 0 时关节系在父刚体系里的位姿，与关节系里的转轴。 */
struct ChainJoint
{
    math::Vector3 position{};                  // m
    math::Matrix3 rotation{IDENTITY_ROTATION}; // 关节系到父刚体系的旋转
    math::Vector3 axis{0.0F, 0.0F, 1.0F};      // 单位向量
};

/** 关节后面那个刚体的质量与质心（刚体系 = 关节系转过 q 之后，m）。 */
struct ChainLink
{
    float mass_kg{0.0F};
    math::Vector3 center_of_mass{};
};

/** 刚体系在基座系里的位姿：p_基座 = rotation · p_刚体 + position。 */
struct ChainFrame
{
    math::Matrix3 rotation{IDENTITY_ROTATION};
    math::Vector3 position{};
};

/**
 * @brief N 个转动关节串联的刚体链：正运动学与重力平衡力矩。
 *
 * - 第 i 个关节连接父刚体（i = 0 时是基座）与第 i 个刚体；刚体系原点就是关节系原点。
 * - `update(q)` 算各刚体系在基座系里的位姿；`point()`、`direction()` 把刚体上的点、方向换到基座系。
 * - `holding_torque(g)`：基座系里的重力加速度为 g（水平放置时 (0, 0, −9.81)）时，静止平衡重力
 *   所需的各关节力矩，正向按转轴右手定则（与 MuJoCo 的 qfrc_bias 同号）。基座倾斜时把 g 换到基座系。
 * - 关节角是模型关节角（q = 0 是建模位姿）；电机与关节之间的符号、零位、减速比由调用方处理。
 * - 纯计算、无堆分配、不读时间；单位 SI。
 */
template <std::size_t N>
class SerialChain final
{
  public:
    static_assert(N > 0U, "链里至少一个关节");
    static constexpr std::size_t JOINT_COUNT{N};

    struct Config
    {
        std::array<ChainJoint, N> joints{};
        std::array<ChainLink, N> links{};
    };

    /**
     * @brief 检查并保存参数；转轴会归一化。
     * @return 有非有限值、转轴长度离 1 超过 1%、旋转阵不正交或质量为负时 false。
     */
    [[nodiscard]] bool init(const Config &config) noexcept
    {
        initialized_ = false;
        updated_ = false;
        Config checked = config;
        for (std::size_t i = 0U; i < N; ++i)
        {
            ChainJoint &joint = checked.joints[i];
            const ChainLink &link = checked.links[i];
            if (!math::is_finite(joint.position) || !math::is_finite(link.center_of_mass) ||
                !std::isfinite(link.mass_kg) || link.mass_kg < 0.0F || !is_rotation(joint.rotation))
            {
                return false;
            }
            const float length = math::norm(joint.axis);
            if (!std::isfinite(length) || std::fabs(length - 1.0F) > 0.01F || !math::normalize(joint.axis))
            {
                return false;
            }
        }
        config_ = checked;
        initialized_ = true;
        return true;
    }

    /**
     * @brief 正运动学。
     * @return 未初始化或关节角非有限时 false，原来的位姿不改。
     */
    [[nodiscard]] bool update(const std::array<float, N> &joint_rad) noexcept
    {
        if (!initialized_)
        {
            return false;
        }
        for (const float value : joint_rad)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
        ChainFrame parent{};
        for (std::size_t i = 0U; i < N; ++i)
        {
            const ChainJoint &joint = config_.joints[i];
            ChainFrame &frame = frames_[i];
            frame.position = add(parent.position, rotate(parent.rotation, joint.position));
            frame.rotation = math::multiply(math::multiply(parent.rotation, joint.rotation),
                                            axis_rotation(joint.axis, joint_rad[i]));
            parent = frame;
        }
        updated_ = true;
        return true;
    }

    /** 第 link 个刚体系在基座系里的位姿（先 `update()`）。 */
    [[nodiscard]] const ChainFrame &frame(std::size_t link) const noexcept
    {
        return frames_[link < N ? link : N - 1U];
    }

    /** 第 link 个刚体上的点（刚体系）在基座系里的位置。 */
    [[nodiscard]] math::Vector3 point(std::size_t link, const math::Vector3 &local) const noexcept
    {
        const ChainFrame &value = frame(link);
        return add(value.position, rotate(value.rotation, local));
    }

    /** 第 link 个刚体上的方向（刚体系）在基座系里的方向。 */
    [[nodiscard]] math::Vector3 direction(std::size_t link, const math::Vector3 &local) const noexcept
    {
        return rotate(frame(link).rotation, local);
    }

    /** 第 joint 个关节的转轴在基座系里的方向。 */
    [[nodiscard]] math::Vector3 axis(std::size_t joint) const noexcept
    {
        return direction(joint, config_.joints[joint < N ? joint : N - 1U].axis);
    }

    /**
     * @brief 平衡重力的关节力矩（先 `update()`）。
     * @param gravity 基座系里的重力加速度（m/s²）。
     * @return 未初始化、没有 `update()` 过或 gravity 非有限时 false，输出不改。
     */
    [[nodiscard]] bool holding_torque(const math::Vector3 &gravity, std::array<float, N> &torque) const noexcept
    {
        if (!initialized_ || !updated_ || !math::is_finite(gravity))
        {
            return false;
        }
        // 从末端往回累加：M = Σ m，S = Σ m·c（基座系）；关节 j 的力矩 = −a_j · ((S − M·p_j) × g)
        float mass = 0.0F;
        math::Vector3 moment{};
        std::array<float, N> result{};
        for (std::size_t k = N; k > 0U; --k)
        {
            const std::size_t j = k - 1U;
            const ChainLink &link = config_.links[j];
            mass += link.mass_kg;
            moment = add(moment, scale(point(j, link.center_of_mass), link.mass_kg));
            const math::Vector3 lever = add(moment, scale(frames_[j].position, -mass));
            result[j] = -math::dot(axis(j), math::cross(lever, gravity));
        }
        torque = result;
        return true;
    }

    [[nodiscard]] const Config &config() const noexcept
    {
        return config_;
    }

    [[nodiscard]] bool is_initialized() const noexcept
    {
        return initialized_;
    }

  private:
    static math::Vector3 add(const math::Vector3 &first, const math::Vector3 &second) noexcept
    {
        return math::Vector3{first.x + second.x, first.y + second.y, first.z + second.z};
    }

    static math::Vector3 scale(const math::Vector3 &value, float factor) noexcept
    {
        return math::Vector3{value.x * factor, value.y * factor, value.z * factor};
    }

    static math::Vector3 rotate(const math::Matrix3 &rotation, const math::Vector3 &value) noexcept
    {
        const float *r = rotation.value;
        return math::Vector3{r[0] * value.x + r[1] * value.y + r[2] * value.z,
                             r[3] * value.x + r[4] * value.y + r[5] * value.z,
                             r[6] * value.x + r[7] * value.y + r[8] * value.z};
    }

    /** 绕单位轴 a 转 angle 的旋转阵（罗德里格斯公式）。 */
    static math::Matrix3 axis_rotation(const math::Vector3 &a, float angle) noexcept
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        const float t = 1.0F - c;
        return math::Matrix3{{t * a.x * a.x + c,
                              t * a.x * a.y - s * a.z,
                              t * a.x * a.z + s * a.y,
                              t * a.x * a.y + s * a.z,
                              t * a.y * a.y + c,
                              t * a.y * a.z - s * a.x,
                              t * a.x * a.z - s * a.y,
                              t * a.y * a.z + s * a.x,
                              t * a.z * a.z + c}};
    }

    /** 有限、正交（RᵀR ≈ I，容差 1e-3）且行列式为正。 */
    static bool is_rotation(const math::Matrix3 &rotation) noexcept
    {
        for (const float value : rotation.value)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
        const math::Matrix3 product = math::multiply_transposed_first(rotation, rotation);
        for (std::size_t i = 0U; i < 9U; ++i)
        {
            const float expected = IDENTITY_ROTATION.value[i];
            if (std::fabs(product.value[i] - expected) > 1.0e-3F)
            {
                return false;
            }
        }
        const float *r = rotation.value;
        const float determinant = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) +
                                  r[2] * (r[3] * r[7] - r[4] * r[6]);
        return determinant > 0.0F;
    }

    Config config_{};
    std::array<ChainFrame, N> frames_{};
    bool initialized_{false};
    bool updated_{false};
};

} // namespace kinematics

#endif // LIB_KINEMATICS_SERIAL_CHAIN_HPP
