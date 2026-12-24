#ifndef GIMBAL_YAW_SPLIT_HPP
#define GIMBAL_YAW_SPLIT_HPP

#include "topics/command.hpp"

namespace gimbal
{

/**
 * 离目标还有 distance、每拍速度最多变 acceleration·dt 时，这一拍最多能有多大速度还能恰好停在目标上
 * （离散时间的刹车速度；连续时间的 √(2a·d) 在最后几拍会冲过头）。
 */
[[nodiscard]] float stopping_speed(float distance, float acceleration, float dt) noexcept;

/** `approach_range` 的结果。 */
struct RangeApproach
{
    float angle_rad; // 这一拍的关节目标
    float rate;      // 角速度前馈
    bool braked;     // 按剩余距离限了速
};

/**
 * 关节目标往范围端点走时按剩余距离限速：这一拍最多走 stopping_speed(离端点的距离, deceleration)·dt，
 * 走到端点时速度正好降到零。不这样的话目标带着速度一头停在端点上，控制回路会冲过端点。离开端点的方向不限。
 * previous 是上一拍的关节目标，wanted 是这一拍想要的（已钳到 [minimum, maximum]），rate 是想要的角速度前馈。
 */
[[nodiscard]] RangeApproach approach_range(
    float previous, float wanted, float rate, float minimum, float maximum, float deceleration, float dt) noexcept;

/**
 * @brief 大小 yaw 的分配：大 yaw 慢、带跟随窗口，小 yaw 补枪管朝向。纯计算、SI 单位、不读时间。
 *
 * 机构：大 yaw → 小 yaw，都是竖直轴，关节角 0 时枪管朝底盘正前，左转为正。
 * - 期望朝向 h = wrap(瞄准 yaw − 底盘 yaw)。
 * - 大 yaw 跟 h，`FOLLOW` 时钳到 ±跟随窗口。目标再经速度、加速度受限的曲线（带角速度前馈），快到窗口边缘时
 *   提前刹车，不会冲过去。
 * - `Input::limit_rad` 是 |θ| 的硬上限，与底盘模式无关，和跟随窗口取较小的；已经在上限外时目标按曲线回到上限。
 * - 跟随窗口"只收不放"：刚退出小陀螺时 |θ| 可能很大、大 yaw 目标还在转。允许范围从"当前 |θ|""曲线现在的位置"
 *   "曲线现在刹车能停下的位置"三者中较大的起，随底盘追上而收紧，所以目标不会越过允许范围。
 * - 目标与测量差超过 `big_yaw_resync_rad` 视为失步（电机掉电重上、编码器重新计圈、被拦住后松开），
 *   曲线从测量值重新开始，不以最大力矩去追累计的圈数。
 * - 小 yaw 补 wrap(h − 大 yaw 测量值)，钳到调用方给的行程；大 yaw 慢、被钳时枪管朝向由它补。
 */
class YawSplit final
{
  public:
    struct Parameters
    {
        float follow_window_rad;           // FOLLOW 时 |θ| 的上限，θ = 大 yaw 关节角
        float big_yaw_rate_rad_per_second; // 大 yaw 目标相对底盘的最大角速度
        float big_yaw_acceleration_rad_per_second2; // 大 yaw 目标的最大角加速度：靠近窗口边缘时按它提前刹车
        float big_yaw_resync_rad; // 大 yaw 目标与测量差超过它视为失步，目标曲线从测量值重新开始
    };

    struct Input
    {
        topics::command::ChassisMode chassis; // 批准的底盘模式：FOLLOW 时用跟随窗口
        float heading_rad;                    // h = wrap(瞄准 yaw − 底盘 yaw)
        float relative_rate;                  // 瞄准 yaw 角速度 − 底盘 yaw 角速度，rad/s
        float big_yaw_rad;                    // 大 yaw 关节角（测量，任意圈数）
        float big_yaw_rate;                   // rad/s
        // |θ| 的硬上限，任何底盘模式都生效（折叠云台收起时防干涉）；π 表示不限
        float limit_rad{3.14159265F};
    };

    struct Output
    {
        float big_yaw_rad;      // 大 yaw 目标（关节角，已展开到测量值附近）
        float big_yaw_rate;     // 角速度前馈
        float small_yaw_rad;    // 小 yaw 目标（关节角，已钳到行程）
        float small_yaw_rate;   // 被钳住时为 0
        float follow_bound_rad; // 这一拍大 yaw 允许的 |θ|
    };

    /** 检查参数。无效时返回 false，状态不变。 */
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;

    /** 上电或重新使能：大 yaw 曲线从测量值开始（非有限时从 0），跟随窗口放开。 */
    void reset(float big_yaw_rad) noexcept;

    /** 算一拍大 yaw 的目标与跟随窗口。调用方保证 dt > 0、输入有限。 */
    void step_big_yaw(const Input &input, float dt, Output &output) noexcept;

    /** 小 yaw 补大 yaw 没到的部分，钳到 [minimum, maximum]。调用方保证输入有限。 */
    static void small_yaw(const Input &input, float minimum_rad, float maximum_rad, Output &output) noexcept;

  private:
    Parameters parameters_{};
    float follow_bound_rad_{0.0F};
    float big_reference_rad_{0.0F}; // 大 yaw 目标曲线（关节角，连续）
    float big_reference_rate_{0.0F};
    bool following_{false}; // 上一拍批准的是 FOLLOW
};

} // namespace gimbal

#endif // GIMBAL_YAW_SPLIT_HPP
