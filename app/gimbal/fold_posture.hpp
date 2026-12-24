#ifndef GIMBAL_FOLD_POSTURE_HPP
#define GIMBAL_FOLD_POSTURE_HPP

#include "gimbal/yaw_split.hpp"
#include "lib/kinematics/four_bar.hpp"
#include "topics/command.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace gimbal
{

/**
 * @brief 折叠云台的姿态管理：折叠两态、小陀螺联锁、大小 yaw 分配与跟随夹角。纯计算、SI 单位、不读时间。
 *
 * 机构：大 yaw → 小 yaw（都是竖直轴）→ 折叠臂（小 yaw 上的电机经四连杆驱动）→ pitch。
 * 关节角按整车模型的约定：q = 0 是 CAD 位姿（折叠收起），yaw 左转为正，折叠臂抬起为正，pitch 低头为正，
 * 所以枪管相对底盘平面的俯仰（低头为正）= 折叠角 + pitch 关节角。折叠关节的测量与目标都用电机角。
 *
 * - 折叠只有两种形态：收起（`stowed_motor_rad`）与展开（`deployed_motor_rad`，四连杆输出死点附近，
 *   重力不能反推电机）。过渡先"准备"（大小 yaw 回中、枪管转到过渡俯仰、底盘转速降到 `spin_stop_rate` 以下），
 *   到位后折叠电机按梯形曲线走到目标，到达后误差在容差内保持 `settle_time_s` 才算完成。过渡中途改请求就从
 *   当前曲线位置掉头。
 * - 收纳锁零：完全收起（收起、空闲）时不瞄准，大 yaw、小 yaw 都回到零位（大 yaw 经目标曲线限速、取最近的零位），
 *   pitch 停在承托位，上装与底盘固连。大小 yaw 在零位容差 `settle_tolerance_rad` 以内保持 `settle_time_s` 后
 *   许可手动转向（`steer_permitted`，仲裁把 yaw 摇杆改给底盘的 wz）；任一偏离超过 `transition_tracking_tolerance_rad`
 *   持续 `transition_tracking_time_s` 就撤销，回到容差以内再保持够时间才重新许可。离开收起、空闲时立刻撤销。
 * - 小陀螺只在展开锁止（`locked`）且请求展开时批准，否则改发 `FOLLOW`；收起前底盘还在转就先等它停下。
 *   锁止按实测确认：折叠电机在确认窗口里保持 `settle_time_s` 才算锁止（正常展开在过渡的到位保持里已经确认）。
 *   确认窗口是展开位往收起一侧 `settle_tolerance_rad`、往死点一侧取 `settle_tolerance_rad` 与 `deployed_limit_motor_rad`
 *   中更近的那个。锁止后，往收起一侧偏离超过两倍容差、或越过 `deployed_limit_motor_rad`，累计 `settle_time_s` 就撤销；
 *   偏离的计时只在回到确认窗口时清零，夹在两者之间时停着不清（反馈在撤销阈值附近来回也撤得掉）。
 *   上电、重新使能时即使停在展开位，也要重新确认；离开展开、空闲（开始收起）时立刻撤销。
 *   失去锁止不自动收起，折叠照旧保持在展开位。
 * - 大小 yaw 的分配（跟随窗口、大 yaw 目标曲线、失步重同步、小 yaw 补偿）由 `YawSplit` 算，见那里的说明；
 *   只在展开、空闲与等底盘停转时瞄准（这两种时候折叠都在展开位，小 yaw 用展开的行程）。
 *   过渡期间（准备、移动、到位保持）与收纳时不瞄准：大 yaw 的期望朝向取零位，小 yaw 回中。
 * - pitch 只在展开锁止（且请求展开）时跟瞄准：关节目标 = 瞄准俯仰 − 折叠角（测量电机角经四连杆正解），钳到展开的范围。
 *   其余时候 pitch 锁着、不接瞄准：收起时停在承托位（枪管保持 `transition_barrel_pitch_rad`，按名义收起位的折叠角算）；
 *   折叠变化的指令下发之后（等底盘停转、准备、移动、到位保持，包括中途掉头）以及展开了还没锁止时，
 *   枪管保持 `transition_barrel_pitch_rad`，pitch 随折叠反着转。
 * - 折叠电机移动时持续核对 pitch 与大小 yaw 的跟踪、底盘的实际转速：任一误差超过 `transition_tracking_tolerance_rad`
 *   或底盘转速到 `spin_stop_rate`，持续 `transition_tracking_time_s`，曲线停在当前位置（`transition_paused`），
 *   恢复同样久再接着走。收展期间云台报不许跟随，底盘只平移；转速检查管的是外力带转。
 * - 折叠电机卡住：移动时电机测量与曲线差超过 `transition_tracking_tolerance_rad` 持续 `fold_stall_time_s`，
 *   或到位保持 `settle_timeout_s` 还没完成，判为卡住（`fold_stalled`）：曲线停在电机当时的位置（不再顶着），
 *   阶段不变，pitch 仍锁着、小陀螺与跟随都不许可。折叠请求改变（掉头）或重新使能才解除，从卡住的位置接着走。
 */
class FoldPosture final
{
  public:
    enum class Fold : std::uint8_t
    {
        STOWED = 0U,
        DEPLOYING = 1U,
        DEPLOYED = 2U,
        STOWING = 3U
    };

    /** 过渡分两段：先把大小 yaw 回中、枪管转到过渡俯仰，再动折叠电机（期间 pitch 随折叠反着转，枪管俯仰不变）。 */
    enum class Stage : std::uint8_t
    {
        IDLE = 0U,     // 不在过渡
        PREPARE = 1U,  // 大小 yaw 回中、枪管转到过渡俯仰、等底盘转速降下来
        MOVE = 2U,     // 折叠电机按曲线走
        SETTLE = 3U,   // 曲线已到目标，等误差进容差并保持
        WAIT_SPIN = 4U // 收起前等底盘停转
    };

    /** 展开锁止的状态（小陀螺只在 LOCKED、DEVIATING 时许可）。 */
    enum class Lock : std::uint8_t
    {
        NOT_DEPLOYED = 0U, // 不在展开、空闲
        CONFIRMING = 1U, // 展开、空闲，等折叠在确认窗口里保持够时间（一直停在这里就是没到位或卡住）
        LOCKED = 2U,   // 已锁止
        DEVIATING = 3U // 已锁止，但折叠在撤销区里、正在累计
    };

    /** 关节下标：输出与测量都按这个顺序。 */
    enum Joint : std::size_t
    {
        BIG_YAW = 0U,
        SMALL_YAW = 1U,
        FOLD_MOTOR = 2U,
        PITCH = 3U
    };
    static constexpr std::size_t JOINT_COUNT{4U};

    struct Range
    {
        float minimum_rad;
        float maximum_rad;
    };

    struct Parameters
    {
        kinematics::FourBar::Config four_bar; // 折叠电机角 → 折叠角
        float stowed_motor_rad;               // 收起位的折叠电机角
        float deployed_motor_rad;             // 展开位的折叠电机角（死点之前）
        float deployed_limit_motor_rad; // 展开侧不许越过的折叠电机角（在展开位与死点之间，越过就撤销锁止）
        float fold_rate_rad_per_second; // 折叠电机过渡时的最大角速度
        float fold_acceleration_rad_per_second2;
        float settle_tolerance_rad;        // 过渡各步"到位"的容差（关节角）
        float settle_time_s;               // 折叠电机进容差后保持这么久才算完成
        float follow_window_rad;           // FOLLOW 时 |θ| 的上限，θ = 大 yaw 关节角
        float big_yaw_rate_rad_per_second; // 大 yaw 目标相对底盘的最大角速度
        float big_yaw_acceleration_rad_per_second2; // 大 yaw 目标的最大角加速度：靠近窗口边缘时按它提前刹车
        float big_yaw_resync_rad; // 大 yaw 目标与测量差超过它视为失步，目标曲线从测量值重新开始
        float spin_stop_rate; // 底盘 yaw 角速度低于这个值才开始收起，折叠移动时到这个值就暂停，rad/s
        Range small_yaw_stowed; // 小 yaw 行程（收起）：收纳时小 yaw 锁在零位，只做参数检查（要含 0）
        Range small_yaw_deployed; // 小 yaw 行程（展开）
        Range pitch_stowed;       // pitch 关节范围（收起）
        Range pitch_deployed;     // pitch 关节范围（展开）
        float transition_barrel_pitch_rad; // pitch 锁着时枪管相对底盘平面的俯仰（低头为正），pitch 关节 = 它 − 折叠角
        float transition_tracking_tolerance_rad; // 折叠移动时 pitch、小 yaw 允许的跟踪误差
        float transition_tracking_time_s; // 误差超出（或回到容差内）持续这么久，曲线才停（或接着走）
        float fold_stall_time_s;          // 折叠电机跟不上曲线持续这么久判为卡住
        float settle_timeout_s;           // 到位保持这么久还没完成判为卡住
    };

    struct Request
    {
        bool deploy;                          // true 展开，false 收起
        topics::command::ChassisMode chassis; // 操作手要的底盘模式
        float yaw_rad;                        // 世界系瞄准 yaw，左转为正
        float pitch_rad;                      // 枪管相对底盘平面的俯仰，低头为正
        float yaw_rate;                       // rad/s，前馈
        float pitch_rate;
    };

    struct Measurement
    {
        float chassis_yaw_rad; // 底盘世界系 yaw（任意圈数）
        float chassis_yaw_rate;
        std::array<float, JOINT_COUNT> angle_rad; // 关节角；折叠是电机角
        std::array<float, JOINT_COUNT> rate;      // rad/s
    };

    struct Target
    {
        float angle_rad; // 大 yaw 已展开到测量值附近（误差不超过半圈）
        float rate;      // 角速度前馈
    };

    struct Output
    {
        std::array<Target, JOINT_COUNT> joints;
        Fold fold;
        Stage stage;
        topics::command::ChassisMode chassis; // 批准的底盘模式
        float yaw_joint_rad;                  // θ = 大 yaw 关节角，回绕到 (−π, π]，给底盘跟随
        float yaw_joint_rate;                 // θ̇
        float fold_rad;                       // 测量的折叠角（四连杆正解）
        float fold_ratio;                     // d折叠/d电机
        float follow_bound_rad;               // 这一拍大 yaw 允许的 |θ|
        bool aiming;                          // 大小 yaw 在跟瞄准（过渡期间与收纳时为 false）
        bool pitch_free;        // pitch 在跟瞄准（只在展开锁止时）；为 false 时 pitch 锁着
        bool transition_paused; // 折叠移动因 pitch 或小 yaw 跟不上、底盘在转而停着
        bool fold_stalled;      // 折叠电机卡住，曲线停在卡住的位置，等折叠请求改变
        std::uint32_t fold_stall_count;
        bool locked; // 展开锁止已按实测确认（小陀螺只在这时批准）
        bool awaiting_lock; // 刚展开完成、首次锁止还在确认（最长 settle_timeout_s），小陀螺请求可以等着
        Lock lock;            // 锁止的细分状态，给观测用
        bool steer_permitted; // 收纳锁零已稳住：大小 yaw 在零位，允许底盘手动转向
    };

    /** 检查参数并初始化四连杆。无效时返回 false，状态不变。 */
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;

    /** 上电或重新使能：电机角靠近展开位判为 DEPLOYED，否则按收起处理（不在收起位就走一次收起）。 */
    void reset(const Measurement &measurement) noexcept;

    /**
     * @brief 算一拍。
     * @return 未初始化、dt 非法或测量非有限时 false，output 不动、状态不动。
     */
    [[nodiscard]] bool step(const Request &request, const Measurement &measurement, float dt, Output &output) noexcept;

    [[nodiscard]] Fold fold() const noexcept
    {
        return fold_;
    }

    /** 折叠电机角在展开到位的确认窗口里（与锁止的确认条件相同，只看这一拍的角度）。init 之前一律 false。 */
    [[nodiscard]] bool at_deployed(float motor_rad) const noexcept;

    /** 折叠电机角在锁止的撤销区里（往收起一侧偏离超过两倍容差，或越过展开侧界限），只看这一拍。init 之前一律 true。 */
    [[nodiscard]] bool leaving_deployed(float motor_rad) const noexcept;

  private:
    void start_transition(Fold fold) noexcept;
    void stall_fold(float motor_rad) noexcept; // 折叠电机卡住：曲线停在电机当时的位置
    void advance_profile(float goal, float dt) noexcept;
    [[nodiscard]] float goal_motor() const noexcept;
    void update_lock(float motor, float dt) noexcept;
    void update_steer(const Measurement &measurement, float dt) noexcept;

    kinematics::FourBar four_bar_{};
    Parameters parameters_{};
    Fold fold_{Fold::STOWED};
    Stage stage_{Stage::IDLE};
    float profile_angle_{0.0F}; // 折叠电机曲线的当前位置
    float profile_rate_{0.0F};
    float settle_elapsed_s_{0.0F};
    float settle_total_s_{0.0F}; // 到位保持已经用了多久
    bool fold_stalled_{false};
    float fold_stall_elapsed_s_{0.0F}; // 折叠电机跟不上曲线的持续时间
    std::uint32_t fold_stall_count_{0U};
    bool locked_{false};
    float lock_elapsed_s_{0.0F};   // 没锁止时：在展开位容差以内的持续时间
    float unlock_elapsed_s_{0.0F}; // 锁止时：在撤销区里的累计时间
    Lock lock_{Lock::NOT_DEPLOYED};
    bool awaiting_lock_{false}; // 刚展开完成、还没锁止过
    float awaiting_lock_elapsed_s_{0.0F};
    bool steer_{false};              // 收纳锁零已稳住，许可手动转向
    float steer_elapsed_s_{0.0F};    // 零位判据与 steer_ 不一致（该许可或该撤销）的持续时间
    bool paused_{false};             // 折叠曲线因跟踪误差停着
    float tracking_elapsed_s_{0.0F}; // 跟踪误差与 paused_ 不一致（该停或该走）的持续时间
    float stowed_fold_rad_{0.0F};    // 名义收起位的折叠角
    float last_fold_rad_{0.0F};      // 四连杆正解失败（死点附近）时沿用
    float last_ratio_{0.0F};
    YawSplit yaw_{};
    bool initialized_{false};
    bool has_reset_{false};
};

} // namespace gimbal

#endif // GIMBAL_FOLD_POSTURE_HPP
