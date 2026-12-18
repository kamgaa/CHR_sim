#include <array>
#include <cmath>
#include <gtest/gtest.h>

#include "palletrone_flight_controller/allocation.hpp"

using palletrone_flight_controller::allocate_x;
using palletrone_flight_controller::RotorGeometry;

namespace {
constexpr RotorGeometry aircraft{
  true, .380, .01813375165, .011643739901, .5, 38.4616813, .7853981633974483};
using Vec = std::array<double, 3>;
}  // namespace

TEST(Allocation380, CombinedWrenchAtCenterOfMass) {
  // Independent reconstruction from the four measured pivot coordinates,
  // outward tilt axes and reaction gear ratios, in FL FR RL RR order.
  const Vec force{2.5, -1.7, 27.7581025376};
  const Vec moment{.14, -.21, .08};
  const auto cmd = allocate_x(force, moment, aircraft);
  EXPECT_FALSE(cmd.saturated);
  EXPECT_NEAR(cmd.residual, 0., 1e-10);
  const double x[] = {.2687005769, .2687005769, -.2687005769, -.2687005769};
  const double y[] = {.2687005769, -.2687005769, .2687005769, -.2687005769};
  const double gear[] = {-.01813375165, .01813375165, .01813375165, -.01813375165};
  Vec f{}, t{};
  for (int i = 0; i < 4; ++i) {
    const double h = cmd.thrust[i] * std::sin(cmd.servo[i]);
    const double fx = y[i] / .380 * h, fy = -x[i] / .380 * h;
    const double fz = cmd.thrust[i] * std::cos(cmd.servo[i]);
    f[0] += fx; f[1] += fy; f[2] += fz;
    t[0] += y[i] * fz - .011643739901 * fy + gear[i] * fx;
    t[1] += .011643739901 * fx - x[i] * fz + gear[i] * fy;
    t[2] += x[i] * fy - y[i] * fx + gear[i] * fz;
  }
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(f[axis], force[axis], 1e-8);
    EXPECT_NEAR(t[axis], moment[axis], 1e-8);
  }
}

TEST(Allocation380, YawAndLegacyOrder) {
  const RotorGeometry legacy{false, .229, .0181, 0., .5, 38.52, .7};
  const Vec lift{0., 0., 28.}, positive_yaw{0., 0., .1};
  const auto xl = allocate_x(lift, positive_yaw, aircraft);
  const auto chr = allocate_x(lift, positive_yaw, legacy);
  EXPECT_LT(xl.thrust[0], 7.);
  EXPECT_GT(xl.thrust[1], 7.);
  EXPECT_GT(xl.thrust[2], 7.);
  EXPECT_LT(xl.thrust[3], 7.);
  EXPECT_GT(chr.thrust[0], 7.);
  EXPECT_LT(chr.thrust[1], 7.);
  EXPECT_GT(chr.thrust[2], 7.);
  EXPECT_LT(chr.thrust[3], 7.);
}

TEST(Allocation380, BoundsAndTiltSaturation) {
  const auto tilt = allocate_x({80., 0., 28.}, {}, aircraft);
  EXPECT_TRUE(tilt.saturated);
  for (double angle : tilt.servo) {
    EXPECT_NEAR(std::abs(angle), std::acos(-1.) / 4., 1.e-10);
  }
  const auto within = allocate_x({16., 0., 28.}, {}, aircraft);
  EXPECT_FALSE(within.saturated);
  EXPECT_GT(within.servo[0], std::acos(-1.) / 6.);
  EXPECT_GT(tilt.residual, 0.);
  const auto limit = allocate_x({12., 20., 27.76}, {4., -4., 3.}, aircraft);
  EXPECT_TRUE(limit.saturated);
  for (int i = 0; i < 4; ++i) {
    EXPECT_LE(std::abs(limit.servo[i]), aircraft.max_tilt);
    EXPECT_LE(limit.thrust[i], aircraft.max_thrust);
    EXPECT_GE(limit.thrust[i], aircraft.min_thrust);
  }
}

TEST(Allocation380, StaticOffCenterLoad) {
  auto loaded = aircraft;
  loaded.com_x = .04372845;
  loaded.com_y = .00010340;
  loaded.pivot_above_com = .08034556;
  const auto c = allocate_x({0., 0., 50.3527}, {}, loaded);
  EXPECT_FALSE(c.saturated);
  double mx = 0., my = 0.;
  for (int i = 0; i < 4; ++i) {
    const double x = (i < 2 ? 1. : -1.) * .38 / std::sqrt(2.);
    const double y = (i % 2 ? -1. : 1.) * .38 / std::sqrt(2.);
    mx += (y - loaded.com_y) * c.thrust[i];
    my -= (x - loaded.com_x) * c.thrust[i];
    EXPECT_DOUBLE_EQ(c.servo[i], 0.);
  }
  EXPECT_NEAR(mx, 0., 1.e-10);
  EXPECT_NEAR(my, 0., 1.e-10);
}
