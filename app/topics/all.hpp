#ifndef TOPICS_ALL_HPP
#define TOPICS_ALL_HPP

#include "middleware/topic/topic.hpp"
#include "topics/bringup.hpp"
#include "topics/chassis.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "topics/pc_link.hpp"
#include "topics/power.hpp"
#include "topics/referee.hpp"
#include "topics/remote.hpp"
#include "topics/safety.hpp"

#include <array>

// 本产品的全部 topic，给调试通道列出名字与观测计数（app/topics/README.md）。新增 topic 时同步加入。

namespace topics
{

inline constexpr std::array<const topic::TopicBase *, 24> ALL{
    &bringup::heartbeat, &bringup::imu_event, &bringup::imu,     &bringup::sbus,      &safety::stop,
    &imu::event,         &imu::attitude,      &pc_link::control, &remote::input,      &command::gimbal,
    &gimbal::state,      &referee::match,     &referee::self,    &referee::power,     &referee::ammo,
    &referee::team,      &referee::field,     &referee::events,  &referee::link,      &referee::map_command,
    &power::measurement, &command::chassis,   &chassis::state,   &imu::head_attitude,
};

} // namespace topics

#endif // TOPICS_ALL_HPP
