#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace palletrone_flight_controller {

struct Allocation {
  std::array<double, 4> thrust{};
  std::array<double, 4> servo{};
  double residual{0.0};
  bool saturated{false};
};

struct RotorGeometry {
  bool xl430;
  double radius;
  double reaction;
  double pivot_above_com;
  double min_thrust;
  double max_thrust;
  double max_tilt;
  double com_x{0.};
  double com_y{0.};
};

// FLU axes. Return commands in each MJCF's native actuator order.
// CHR: FL, RL, RR, FR. Palletrone 380 XL430: FL, FR, RL, RR.
inline Allocation allocate_x(const std::array<double, 3> &force,
                             std::array<double, 3> torque, const RotorGeometry &g) {
  using Four = std::array<double, 4>;
  constexpr double q = 0.7071067811865476;
  const Four x = g.xl430 ? Four{1, 1, -1, -1} : Four{1, -1, -1, 1};
  const Four y = g.xl430 ? Four{1, -1, 1, -1} : Four{1, 1, -1, -1};
  const Four spin = g.xl430 ? Four{-1, 1, 1, -1} : Four{1, -1, 1, -1};
  const double lever = g.radius * q;
  Four horizontal{}, vertical{};
  // Shift the desired moment from the nominal COM to the thrust-axis centre.
  // These are static aircraft parameters, independent of auxiliary actuators.
  torque[0] += g.com_y * force[2];
  torque[1] -= g.com_x * force[2];
  torque[2] += g.com_x * force[1] - g.com_y * force[0];
  vertical.fill(force[2] / 4.);
  for (std::size_t i = 0; i < 4; ++i) {
    // Positive tilt about the outward arm points along t = (y, -x)/sqrt(2).
    const double tx = y[i] * q;
    const double ty = -x[i] * q;
    horizontal[i] = .5 * (tx * force[0] + ty * force[1]);
    if (g.xl430) {
      // The 70 mm hub-to-pivot vector is parallel to thrust. Only the
      // pivot and the horizontal part of the drag torque contribute here.
      torque[0] -= horizontal[i] * (-g.pivot_above_com * ty + spin[i] * g.reaction * tx);
      torque[1] -= horizontal[i] * (g.pivot_above_com * tx + spin[i] * g.reaction * ty);
    }
  }

  Allocation result;
  // Preserve the original roll, pitch, yaw priority under saturation.
  const auto add_moment = [&](const Four &directions, double amount) {
    double scale = 1.;
    for (std::size_t i = 0; i < 4; ++i) {
      const double delta = amount * directions[i];
      if (delta > 0.) scale = std::min(scale, (g.max_thrust - vertical[i]) / delta);
      if (delta < 0.) scale = std::min(scale, (g.min_thrust - vertical[i]) / delta);
    }
    scale = std::clamp(scale, 0., 1.);
    result.saturated |= scale < .999999;
    for (std::size_t i = 0; i < 4; ++i) vertical[i] += scale * amount * directions[i];
  };
  add_moment(y, torque[0] / (4. * lever));
  add_moment(x, -torque[1] / (4. * lever));
  add_moment(spin, torque[2] / (4. * g.reaction));

  auto error = force;
  for (std::size_t i = 0; i < 4; ++i) {
    const double tilt = std::atan2(horizontal[i], std::max(vertical[i], .1));
    result.servo[i] = std::clamp(tilt, -g.max_tilt, g.max_tilt);
    const double cosine = std::cos(result.servo[i]);
    const double thrust = vertical[i] / std::max(cosine, .2);
    result.thrust[i] = std::clamp(thrust, g.min_thrust, g.max_thrust);
    result.saturated |= std::abs(result.thrust[i] - thrust) > 1.e-9 ||
                        std::abs(result.servo[i] - tilt) > 1.e-9;
    const double h = result.thrust[i] * std::sin(result.servo[i]);
    error[0] -= h * y[i] * q;
    error[1] += h * x[i] * q;
    error[2] -= result.thrust[i] * cosine;
  }
  result.residual = std::hypot(error[0], error[1], error[2]);
  return result;
}

}  // namespace palletrone_flight_controller
