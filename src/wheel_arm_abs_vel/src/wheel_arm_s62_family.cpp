#include "wheel_arm_abs_vel/common/wheel_arm_gains.h"
#include <charconv>
#include <iostream>
#include <string_view>

// roslaunch resolves this executable while constructing the parameter tree.
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  const std::string_view argument(argv[1]);
  int version;
  const auto end = argument.data() + argument.size();
  const auto parsed = std::from_chars(argument.data(), end, version);
  if (parsed.ec != std::errc{} || parsed.ptr != end) return 2;
  std::cout << std::boolalpha << HighlyDynamic::isWheelArmS62Family(version) << '\n';
}
