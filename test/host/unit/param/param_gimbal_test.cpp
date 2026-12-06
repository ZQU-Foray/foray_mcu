// 组合流程（第 6 步的验收项）：登记表 + 云台能力 + mock 的区——
// 改参数 → 能力在新姿态上生效 → 保存 → 模拟重启（参数组回到 params.hpp、新建登记表载入快照）
// → 能力第一拍生效。链接 app_gimbal：用的是真的 gimbal::Gimbal 与它的字段表。
#include "gimbal/gimbal.hpp"
#include "middleware/param/registry.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "topics/imu.hpp"

#include <cassert>
#include <cstdint>
#include <cstring>

namespace
{

using SaveResult = param::Registry::SaveResult;

constexpr gimbal::Gimbal::Parameters make_parameters() noexcept
{
    gimbal::Gimbal::Parameters p{};
    p.tunable.yaw.angle = gimbal::AxisLoop::Gains{30.0F, 0.0F, 0.0F, 6.0F};
    p.tunable.yaw.rate = gimbal::AxisLoop::Gains{2.0F, 10.0F, 1.0F, 5.0F};
    p.tunable.pitch.angle = gimbal::AxisLoop::Gains{30.0F, 0.0F, 0.0F, 6.0F};
    p.tunable.pitch.rate = gimbal::AxisLoop::Gains{2.0F, 10.0F, 1.0F, 5.0F};
    p.tunable.pitch_gravity_newton_meter = 0.0F;
    p.yaw = gimbal::Gimbal::AxisParameters{true, -3.0F, 3.0F, 1000.0F};
    p.pitch = gimbal::Gimbal::AxisParameters{true, -0.5F, 0.5F, 1000.0F};
    p.torque_limit_newton_meter = 5.0F;
    p.attitude_timeout_us = 10000U;
    p.enable_timeout_us = 200000U;
    p.command_timeout_us = 100000U;
    return p;
}
constexpr gimbal::Gimbal::Parameters PARAMETERS = make_parameters();

device::Joint g_yaw_joint;
device::Joint g_pitch_joint;
topic::Publisher<topics::imu::Attitude> g_attitude_publisher;

bool bind_joints()
{
    const device::JointLink::Binding binding{
        device::JointLink::TORQUE_ONLY, 10.0F, true, true, device::JointMechanics{}};
    if (!device::JointLink::bind(g_yaw_joint, binding) || !device::JointLink::bind(g_pitch_joint, binding))
    {
        return false;
    }
    device::JointLink::set_available(g_yaw_joint, true);
    device::JointLink::set_available(g_pitch_joint, true);
    return true;
}

void publish_attitude()
{
    topics::imu::Attitude message{};
    message.quaternion = {1.0F, 0.0F, 0.0F, 0.0F};
    message.gyro_rad_per_sec = {0.0F, 0.0F, 0.0F};
    message.timestamp_us = hal::os::now_us();
    message.state = topics::imu::State::READY;
    message.valid = true;
    g_attitude_publisher.publish(message);
}

gimbal::Gimbal::Tunable pending_of(gimbal::Gimbal &capability)
{
    const param::GroupView view = capability.parameters().view();
    gimbal::Gimbal::Tunable value{};
    std::memcpy(&value, view.pending, sizeof(value));
    return value;
}

} // namespace

int main()
{
    mock::reset();
    g_attitude_publisher = topics::imu::attitude.claim_publisher();
    assert(g_attitude_publisher);
    assert(bind_joints());

    // 上电：能力 init（参数组是 params.hpp 的值）→ 登记表 add → load（空区）
    mock::nvs::Region region;
    gimbal::Gimbal capability;
    assert(capability.init(gimbal::Gimbal::Config{&g_yaw_joint, &g_pitch_joint, PARAMETERS, nullptr, 0U}));
    param::Registry registry;
    assert(registry.init(param::Registry::Config{&region}));
    assert(registry.add("gimbal", capability.parameters()));
    assert(registry.load());
    assert(registry.report().storage_available);
    assert(registry.report().snapshot_sequence == 0U);

    // 改一个参数（与调试器走同一条路：写 pending_ 再要求生效），下一份新姿态生效
    gimbal::Gimbal::Tunable tunable = pending_of(capability);
    tunable.pitch.angle.kp = 1.0F;
    capability.parameters().request(tunable);
    assert(capability.parameters().sequence() == 1U);
    publish_attitude();
    capability.step(hal::os::now_us());
    assert(capability.parameters().applied_sequence() == capability.parameters().sequence());
    assert(capability.parameters().rejected_count() == 0U);

    // 请求保存：参数任务每轮最多写一条，三拍（BEGIN、ENTRIES、END）写完
    registry.request_save();
    for (int round = 0; round < 100 && registry.report().saves == 0U; ++round)
    {
        registry.step(hal::os::now_us());
    }
    assert(registry.report().saves == 1U);
    assert(registry.report().last_save == SaveResult::SAVED);
    assert(registry.report().snapshot_sequence == 1U);
    assert(registry.report().used_records == 3U); // 只存了一个字段与默认值的差异
    assert(region.erase_count() == 0U);           // 运行期不擦除

    // 模拟重启：参数组回到 params.hpp 的值，新建登记表从同一块区载入快照
    capability.parameters().init(PARAMETERS.tunable);
    assert(capability.parameters().sequence() == 0U);
    param::Registry restarted;
    assert(restarted.init(param::Registry::Config{&region}));
    assert(restarted.add("gimbal", capability.parameters()));
    assert(restarted.load());
    assert(restarted.report().loaded_fields == 1U);
    assert(restarted.report().unknown_keys == 0U);
    assert(restarted.report().snapshot_sequence == 1U);
    assert(restarted.report().compactions == 0U);
    assert(capability.parameters().sequence() == 1U); // 载入要求生效

    // 能力第一拍：新姿态 → take、检查、accept；改过的那个参数生效，其余的跟默认值
    publish_attitude();
    capability.step(hal::os::now_us());
    assert(capability.parameters().applied_sequence() == capability.parameters().sequence());
    assert(capability.parameters().rejected_count() == 0U);
    const gimbal::Gimbal::Tunable loaded = pending_of(capability);
    assert(loaded.pitch.angle.kp == 1.0F);
    assert(loaded.yaw.angle.kp == PARAMETERS.tunable.yaw.angle.kp);
    assert(loaded.pitch.rate.ki == PARAMETERS.tunable.pitch.rate.ki);
    return 0;
}
