#include <ThunderLibDriverTests/ThunderLibDriverTests.hpp>

#include <ThunderLibDriver/Auto/ThunderAutoTrajectory.hpp>

using namespace thunder;
using Catch::Matchers::WithinAbs;

#define DOUBLE_TOLERANCE 1e-9

TEST_CASE("ThunderAutoTrajectoryTests.ConvertsToWPILibCoordinateSystem", "[ThunderAutoTrajectoryTests]") {
  core::ThunderAutoOutputTrajectoryPoint point;
  point.time = 0_s;
  point.position = core::Point2d(1_m, 2_m);
  point.rotation = core::CanonicalAngle(30_deg);
  point.heading = core::CanonicalAngle(-90_deg);
  point.linearVelocity = 3_mps;
  point.chassisSpeeds = {.vx = 0_mps, .vy = -3_mps, .omega = 1_rad_per_s};

  auto output = std::make_shared<core::ThunderAutoOutputTrajectory>();
  output->points.push_back(point);

  // 16 m long (X), 8 m wide (Y)
  const driver::ThunderAutoTrajectory trajectory(output, core::Measurement2d(16_m, 8_m));

  const driver::ThunderAutoTrajectoryState state = trajectory.getInitialState();

  // 1 m from the blue wall, so 7 m from the center toward the blue wall (+X). 2 m from the right side of the
  // field from the blue driver stations' perspective, which is on the left when facing the blue wall (+Y).
  CHECK_THAT(state.pose.X().value(), WithinAbs(7.0, DOUBLE_TOLERANCE));
  CHECK_THAT(state.pose.Y().value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(state.pose.Rotation().Degrees().value(), WithinAbs(-150.0, DOUBLE_TOLERANCE));
  CHECK_THAT(state.heading.Degrees().value(), WithinAbs(90.0, DOUBLE_TOLERANCE));
  CHECK_THAT(state.chassisSpeeds.vx.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
  CHECK_THAT(state.chassisSpeeds.vy.value(), WithinAbs(3.0, DOUBLE_TOLERANCE));

  // These are the same in both coordinate systems.
  CHECK_THAT(state.chassisSpeeds.omega.value(), WithinAbs(1.0, DOUBLE_TOLERANCE));
  CHECK_THAT(state.linearVelocity.value(), WithinAbs(3.0, DOUBLE_TOLERANCE));
}
