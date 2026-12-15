#ifndef JUSTINA_GAZEBO__VELOCITY_LIMITS_HPP_
#define JUSTINA_GAZEBO__VELOCITY_LIMITS_HPP_

#include <algorithm>
#include <cmath>

namespace justina_gazebo
{

/// Magnitude range of one velocity axis, as enforced by the Robotino driver.
struct VelocityLimits
{
  double min;
  double max;

  /// Zero stays zero; any other value is brought into [min, max], keeping its sign.
  [[nodiscard]] double apply(double velocity) const
  {
    if (velocity == 0.0) {
      return 0.0;
    }
    return std::copysign(std::clamp(std::abs(velocity), min, max), velocity);
  }
};

}  // namespace justina_gazebo

#endif  // JUSTINA_GAZEBO__VELOCITY_LIMITS_HPP_
