// 组合流程：登记表 + 底盘能力 + mock 的区——改参数 → 能力下一拍生效 → 保存 → 模拟重启
// （参数组回到 params.hpp、新建登记表载入快照）→ 能力第一拍生效。链接 app_chassis：
// 用的是真的 chassis::SwerveChassis 与它的 103 项字段表。
#include "chassis/chassis.hpp"
#include "driver/motor/joint.hpp"
#include "middleware/param/registry.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

using SaveResult = param::Registry::SaveResult;

constexpr std::size_t JOINT_COUNT{chassis::SwerveChassis::JOINT_COUNT};
constexpr std::size_t WHEEL_COUNT{chassis::SwerveChassis::WHEEL_COUNT};

chassis::SwerveDrive::Parameters drive_parameters()
{
    return chassis::SwerveDrive::Parameters{
        {{{0.2F, 0.2F}, {-0.2F, 0.2F}, {-0.2F, -0.2F}, {0.2F, -0.2F}}},
        0.06F,
        1.75F,
        0.02F,
        2.0F,
        8.0F,
        3.0F,
        20.0F,
        6.0F,
        0.3F,
        10000U,
    };
}

constexpr chassis::SwerveChassis::Parameters make_parameters()
{
    chassis::SwerveChassis::Parameters p{};
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        p.tunable.speed[index] = {0.5F, 0.0F, 0.0F, 0.0F, 2.46F};
        p.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F};
        p.maximum_torque_newton_meter[index] = 3.69F;
        p.maximum_speed_rad_per_second[index] = 30.0F;
    }
    for (std::size_t index = WHEEL_COUNT; index < JOINT_COUNT; ++index)
    {
        p.tunable.speed[index] = {0.03F, 0.0F, 0.0F, 0.0F, 1.0F};
        p.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 5.0F};
        p.maximum_torque_newton_meter[index] = 2.0F;
        p.maximum_speed_rad_per_second[index] = 30.0F;
    }
    p.tunable.default_dt_seconds = 0.001F;
    p.tunable.vehicle = {0U, 0.1F, 1.0F, 30000U, 0U};
    return p;
}

// drive 里有 std::array，constexpr 的 Parameters 得在函数里拼好再返回
chassis::SwerveChassis::Parameters parameters()
{
    chassis::SwerveChassis::Parameters p = make_parameters();
    p.tunable.drive = drive_parameters();
    return p;
}

constexpr std::size_t CAPTURE_CAPACITY{4U};
std::array<chassis::SwerveChassis::CaptureSample, CAPTURE_CAPACITY> g_capture;
std::array<device::Joint, JOINT_COUNT> g_joints;

bool bind_joints()
{
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        device::JointLink::Binding binding{};
        binding.modes = device::JointLink::TORQUE_ONLY;
        binding.motor_maximum_torque_newton_meter = index < WHEEL_COUNT ? 3.69F : 2.223F;
        if (!device::JointLink::bind(g_joints[index], binding))
        {
            return false;
        }
        device::JointLink::set_available(g_joints[index], true);
        device::JointLink::set_status(g_joints[index], true, false, false, 0U);
    }
    return true;
}

chassis::SwerveChassis::Tunable pending_of(chassis::SwerveChassis &capability)
{
    const param::GroupView view = capability.parameters().view();
    chassis::SwerveChassis::Tunable value{};
    std::memcpy(&value, view.pending, sizeof(value));
    return value;
}

} // namespace

int main()
{
    mock::reset();
    const chassis::SwerveChassis::Parameters config = parameters();
    assert(bind_joints());

    // 上电：能力 init（参数组是 params.hpp 的值）→ 登记表 add → load（空区）
    mock::nvs::Region region;
    chassis::SwerveChassis capability;
    assert(capability.init(chassis::SwerveChassis::Config{{&g_joints[0], &g_joints[1], &g_joints[2], &g_joints[3]},
                                                          {&g_joints[4], &g_joints[5], &g_joints[6], &g_joints[7]},
                                                          config,
                                                          g_capture.data(),
                                                          g_capture.size()}));
    param::Registry registry;
    assert(registry.init(param::Registry::Config{&region}));
    assert(registry.add("chassis", capability.parameters()));
    assert(registry.load());
    assert(registry.report().storage_available);
    assert(registry.report().snapshot_sequence == 0U);

    // 改一个参数（与调试器走同一条路：写 pending_ 再要求生效），下一拍生效
    chassis::SwerveChassis::Tunable tunable = pending_of(capability);
    tunable.speed[0].kp = 0.25F;
    capability.parameters().request(tunable);
    assert(capability.parameters().sequence() == 1U);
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
    capability.parameters().init(config.tunable);
    assert(capability.parameters().sequence() == 0U);
    param::Registry restarted;
    assert(restarted.init(param::Registry::Config{&region}));
    assert(restarted.add("chassis", capability.parameters()));
    assert(restarted.load());
    assert(restarted.report().loaded_fields == 1U);
    assert(restarted.report().unknown_keys == 0U);
    assert(restarted.report().snapshot_sequence == 1U);
    assert(restarted.report().compactions == 0U);
    assert(capability.parameters().sequence() == 1U); // 载入要求生效

    // 能力第一拍：take、整块检查、accept；改过的那个参数生效，其余的跟默认值
    capability.step(hal::os::now_us());
    assert(capability.parameters().applied_sequence() == capability.parameters().sequence());
    assert(capability.parameters().rejected_count() == 0U);
    const chassis::SwerveChassis::Tunable loaded = pending_of(capability);
    assert(loaded.speed[0].kp == 0.25F);
    assert(loaded.speed[1].kp == config.tunable.speed[1].kp);
    assert(loaded.position[4].kp == config.tunable.position[4].kp);
    assert(loaded.drive.maximum_speed_mps == config.tunable.drive.maximum_speed_mps);
    assert(loaded.vehicle.enabled == config.tunable.vehicle.enabled);

    // 录制照旧：请求后下一拍就录一条
    capability.capture().request(2U, 1U);
    capability.step(hal::os::now_us());
    assert(capability.capture().control().count == 1U);
    assert(capability.capture().control().target == 2U);
    return 0;
}
