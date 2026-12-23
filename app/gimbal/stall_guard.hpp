#ifndef GIMBAL_STALL_GUARD_HPP
#define GIMBAL_STALL_GUARD_HPP

#include <cstdint>

namespace gimbal
{

/**
 * 单个关节的卡滞判定：别让卡住的关节一直顶着力矩上限。
 *
 * - 判定：上一拍的输出力矩到了限幅的 `torque_ratio`、方向朝着目标，关节几乎不动（|角速度| ≤ `rate_rad_per_second`），
 *   目标与测量差超过 `error_rad`，同时成立持续 `time_s` 就判为卡滞。
 * - 卡滞后目标停在判定那一拍的测量角（速度 0），只剩阻尼与重力前馈，不再硬顶；`count()` 加 1。
 *   判定的那一拍 `Output::latched` 为真，调用方据此清掉控制律的积分与扰动估计（它们记着顶住的力）。
 * - 解除：上层要的目标从卡住的位置往回退（操作手往反方向推、自瞄目标换到另一侧）就照常跟踪；
 *   还往卡住的方向推或停在原处就一直停着。`reset()`（重新使能、激励结束）也解除。
 *   上层的目标常常从上一拍的关节目标积分（例如 pitch 的减速曲线），所以往回退多少都算，不设门槛。
 * 角度差都按 (−π, π] 回绕，yaw 关节过 ±π 也一样。
 */
class StallGuard final
{
  public:
    struct Parameters
    {
        float torque_ratio;        // 力矩到了限幅的这个比例才算顶着，(0, 1]
        float rate_rad_per_second; // 角速度不超过这个值才算没动
        float error_rad;           // 目标与测量差超过这个值才算没跟上
        float time_s;              // 同时成立持续这么久判为卡滞
    };

    struct Output
    {
        float angle_rad;
        float rate;
        bool latched; // 这一拍刚判为卡滞：调用方要清掉这个关节控制律的积分或扰动估计，否则它还会接着顶
    };

    [[nodiscard]] static bool valid(const Parameters &parameters) noexcept;

    void reset() noexcept;

    /**
     * 每拍调用一次（在算控制量之前）。
     * @param target_rad、target_rate 上层要的目标
     * @param angle_rad、rate 测量
     * @param last_torque 上一拍实际下发的力矩（含重力前馈），limit 是它的限幅
     * @return 实际用的目标：没卡滞时就是上层的目标
     */
    [[nodiscard]] Output update(const Parameters &parameters,
                                float dt,
                                float target_rad,
                                float target_rate,
                                float angle_rad,
                                float rate,
                                float last_torque,
                                float limit) noexcept;

    [[nodiscard]] bool stalled() const noexcept
    {
        return stalled_;
    }

    [[nodiscard]] float held_rad() const noexcept
    {
        return held_rad_;
    }

    /** 卡滞时，这个目标是不是还往卡住的方向（越过卡住的位置）。没卡滞时为假。 */
    [[nodiscard]] bool pushing_into(float target_rad) const noexcept;

    [[nodiscard]] std::uint32_t count() const noexcept
    {
        return count_;
    }

  private:
    bool stalled_{false};
    float held_rad_{0.0F};  // 卡住时的测量角
    float direction_{0.0F}; // 卡住时往哪边顶（+1 或 −1）
    float elapsed_s_{0.0F};
    std::uint32_t count_{0U};
};

} // namespace gimbal

#endif
