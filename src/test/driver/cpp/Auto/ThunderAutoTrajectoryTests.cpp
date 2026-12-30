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

TEST_CASE("ThunderAutoTrajectoryTests.SampleOutsideOfTrajectory", "[ThunderAutoTrajectoryTests]") {
  auto output = std::make_shared<core::ThunderAutoOutputTrajectory>();
  for (int i = 0; i < 3; i++) {
    core::ThunderAutoOutputTrajectoryPoint point;
    point.time = i * 1_s;
    point.position = core::Point2d(1_m + i * 1_m, 2_m);
    output->points.push_back(point);
  }
  output->totalTime = 2_s;

  const driver::ThunderAutoTrajectory trajectory(output, core::Measurement2d(16_m, 8_m));

  // Before the start
  CHECK_THAT(trajectory.sample(-1_s).time.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
  CHECK_THAT(trajectory.sample(-1_s).pose.X().value(), WithinAbs(7.0, DOUBLE_TOLERANCE));

  // Exactly at the end
  CHECK_THAT(trajectory.sample(2_s).time.value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(trajectory.sample(2_s).pose.X().value(), WithinAbs(5.0, DOUBLE_TOLERANCE));

  // Past the end
  CHECK_THAT(trajectory.sample(2.02_s).time.value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(trajectory.sample(2.02_s).pose.X().value(), WithinAbs(5.0, DOUBLE_TOLERANCE));
  CHECK_THAT(trajectory.sample(100_s).pose.X().value(), WithinAbs(5.0, DOUBLE_TOLERANCE));
}
