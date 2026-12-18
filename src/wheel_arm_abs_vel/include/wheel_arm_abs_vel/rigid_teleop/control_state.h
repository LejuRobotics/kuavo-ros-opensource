#pragma once
#include <cstdint>

namespace wheel_arm_abs_vel {
namespace rigid_teleop {

struct ControlStateContract {
  static constexpr uint8_t SOURCE_UNKNOWN = 0;
  static constexpr uint8_t SOURCE_QUEST_CONTROLLER = 1;
  static constexpr uint8_t SOURCE_QUEST_HAND_TRACKING = 2;

  static constexpr uint8_t CONTROL_INACTIVE = 0;
  static constexpr uint8_t CONTROL_ARMED = 1;
  static constexpr uint8_t CONTROL_ACTIVE = 2;
  static constexpr uint8_t CONTROL_HOLD = 3;
  static constexpr uint8_t CONTROL_PREPARE = 4;
};

}  // namespace rigid_teleop
}  // namespace wheel_arm_abs_vel
