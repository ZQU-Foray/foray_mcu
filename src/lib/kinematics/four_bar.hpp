#ifndef LIB_KINEMATICS_FOUR_BAR_HPP
#define LIB_KINEMATICS_FOUR_BAR_HPP

namespace kinematics
{

/** 平面上的点（m）。 */
struct PlanarPoint
{
    float x;
    float y;
};

/**
 * @brief 平面四连杆：输入关节角 ↔ 输出关节角，以及传动比。
 *
 * - 机架上两个铰：输入铰 O₂、输出铰 O₄；输入杆 O₂A、连杆 AB、输出杆 O₄B。
 * - 关节角 = sign × (杆在平面里的方向角 − 零位方向角)，方向角按平面坐标逆时针为正；
 *   sign 取 −1 表示关节的正向与平面逆时针相反（例如平面取 xz、关节绕 +y 转）。
 * - 已知一个杆端求另一个杆端是两圆求交，有两个解。branch 选其中一个：设两圆心 P → Q 的单位向量为 u，
 *   解 = 中点 + branch × h × (−u.y, u.x)。正解的 P、Q 是 A、O₄，反解的 P、Q 是 B、O₂。
 *   在两个死点之间的工作段里分支不变，按装配位姿定一次即可。
 * - 传动比 ratio = d输出关节角 / d输入关节角。力矩按虚功换算：输入侧力矩 = 输出侧力矩 × ratio。
 * - 死点：连杆与输出杆共线时正解退化（ratio → ∞），连杆与输入杆共线时反解退化（ratio → 0）。
 *   夹角离 0° 或 180° 不到 minimum_transmission_rad 时返回 false，调用方据此把目标限在工作段内。
 * - 纯计算、无堆分配、不读时间；单位 SI。
 */
class FourBar final
{
  public:
    struct Config
    {
        PlanarPoint input_pivot{};               // O₂
        PlanarPoint output_pivot{};              // O₄
        float input_length_m{0.0F};              // |O₂A|
        float coupler_length_m{0.0F};            // |AB|
        float output_length_m{0.0F};             // |O₄B|
        float input_zero_rad{0.0F};              // 输入关节角为 0 时 O₂A 的方向角
        float output_zero_rad{0.0F};             // 输出关节角为 0 时 O₄B 的方向角
        float input_sign{1.0F};                  // ±1
        float output_sign{1.0F};                 // ±1
        float output_branch{1.0F};               // 正解取哪个交点，±1
        float input_branch{1.0F};                // 反解取哪个交点，±1
        float minimum_transmission_rad{0.0873F}; // 离死点的最小夹角，默认 5°
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /**
     * @brief 正解：输入关节角 → 输出关节角（折到 (−π, π]）与传动比。
     * @return 未初始化、输入非有限、无解（杆够不着）或在死点附近时 false，输出不改。
     */
    [[nodiscard]] bool output(float input_rad, float &output_rad, float &ratio) const noexcept;

    /**
     * @brief 反解：输出关节角 → 输入关节角（折到 (−π, π]）与传动比（定义同正解）。
     * @return 未初始化、输入非有限、无解或在死点附近时 false，输出不改。
     */
    [[nodiscard]] bool input(float output_rad, float &input_rad, float &ratio) const noexcept;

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
    float minimum_sine_{0.0F};
    bool initialized_{false};
};

} // namespace kinematics

#endif // LIB_KINEMATICS_FOUR_BAR_HPP
