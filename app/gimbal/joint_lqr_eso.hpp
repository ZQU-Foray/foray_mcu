#ifndef GIMBAL_JOINT_LQR_ESO_HPP
#define GIMBAL_JOINT_LQR_ESO_HPP

#include "gimbal/axis_loop.hpp"
#include "lib/estimate/eso.hpp"

namespace gimbal
{

/**
 * @brief 单关节 LQR + 一阶 ESO：角度误差与角速度误差的状态反馈，ESO 用关节角速度估总扰动。
 *
 * 遵守 `AxisLoop` 头注释的九条约定（测量、参考、输出与诊断用同一组类型），另外每拍由调用方给当前姿态下
 * 关节的等效惯量 J（查表），b₀ = 1/(惯量修正系数 × J)：
 * - ESO：`Eso<1>`，测量是关节角速度，输入按加速度给（b₀·τ），所以 b₀ 每拍变化时不用重算增益，
 *   f̂ 的单位是 rad/s²；
 * - 控制：ω_t = sat((k_θ/k_ω)·(θ_r − θ) + ω_r, ω_max)，u₀ = k_ω·(ω_t − ω̂) + α_r，
 *   τ = u₀/b₀ − sat(k_c·f̂/b₀, 补偿限幅) + F̂c·tanh(ω_r/ω_s)。小误差时就是 u₀ = k_θ·e + k_ω·(ω_r − ω̂)，
 *   大误差时按 ω_max 匀速趋近；
 * - 增益在加速度域（k_θ 单位 s⁻²，k_ω 单位 s⁻¹）：b₀ 随姿态变化时闭环带宽不变；
 * - `apply()` 收到的力矩（总限幅之后、去掉重力前馈）减去摩擦前馈，才是 ESO 下一拍的输入：
 *   摩擦前馈那一份不送进 ESO，被限幅削掉的部分 ESO 也看得到。
 *
 * 纯计算、SI 单位、不读时间；不是线程安全的，单一所有者使用。
 */
class JointLqrEso final
{
  public:
    /** 全是 float：调试器在运行中改。 */
    struct Parameters
    {
        float angle_gain;            // k_θ，s⁻²（按闭环带宽 ω_c 取 ω_c²，或用 lqr_design.py 算）
        float rate_gain;             // k_ω，s⁻¹（按 ω_c 取 2ω_c）
        float maximum_rate;          // ω_max，rad/s：大误差时趋近目标的角速度上限
        float observer_bandwidth;    // ω₀，rad/s；ω₀ × 1 ms 不超过 1
        float inertia_scale;         // 惯量修正系数 = 辨识的 J / 模型的 J，初值 1
        float compensation_gain;     // k_c，0–1
        float compensation_limit;    // 扰动补偿力矩的上限，N·m
        float friction_newton_meter; // F̂c，库仑摩擦前馈，N·m
        float friction_speed;        // ω_s，rad/s：摩擦前馈从 0 过渡到 F̂c 的宽度
    };

    using Measurement = AxisLoop::Measurement;
    using Reference = AxisLoop::Reference;
    using Output = AxisLoop::Output;

    /** 检查参数、配置 ESO 并复位。参数无效时返回 false，之后 `update()` 输出 0。 */
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;

    /** 复位：下一次 `update()` 用当时的角速度初始化 ESO，扰动估计清零。 */
    void reset() noexcept;

    /** 换参数、不清状态（ESO 的估计与上一拍的输入都保留）。参数无效或还没 `init()` 时返回 false，什么都不改。 */
    [[nodiscard]] bool retune(const Parameters &parameters) noexcept;

    /**
     * @brief 算一拍。
     * @param inertia 当前姿态下关节的等效惯量（kg·m²，模型查表的值，修正系数在这里乘）。
     * @param dt 这一拍的周期（s）；非正或过大时按 1 ms 算。
     * @note 输入非有限、惯量非正时输出 0，内部状态不动。
     */
    [[nodiscard]] Output
    update(const Measurement &measurement, const Reference &reference, float inertia, float dt) noexcept;

    /** 本周期实际下发的力矩（总限幅之后、去掉调用方的重力前馈）；每次 `update()` 之后调用一次。 */
    void apply(float torque) noexcept;

    [[nodiscard]] bool initialized() const noexcept
    {
        return initialized_;
    }

    /** 总扰动的估计 f̂（rad/s²），给报告看。 */
    [[nodiscard]] float disturbance() const noexcept
    {
        return eso_.disturbance();
    }

    /** 参数是否有效（`init()`、`retune()` 用同一个判据）。 */
    [[nodiscard]] static bool valid(const Parameters &parameters) noexcept;

  private:
    estimate::Eso<1> eso_{};
    Parameters parameters_{};
    float input_gain_{0.0F};         // 这一拍的 b₀
    float friction_{0.0F};           // 这一拍的摩擦前馈，apply() 时扣掉
    float input_{0.0F};              // 上一拍送进 ESO 的力矩（N·m）
    float input_gain_applied_{0.0F}; // 上一拍的 b₀：ESO 的输入是 b₀·τ，要和力矩同一拍
    bool initialized_{false};
};

} // namespace gimbal

#endif
