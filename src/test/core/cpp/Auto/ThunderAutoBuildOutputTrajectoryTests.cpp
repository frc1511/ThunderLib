#include <ThunderLibCoreTests/ThunderLibCoreTests.hpp>

#include <ThunderLibCore/Auto/ThunderAutoProject.hpp>
#include <ThunderLibCore/Auto/ThunderAutoOutputTrajectory.hpp>

using namespace thunder::core;
using Catch::Matchers::WithinAbs;

TEST_CASE("ThunderAutoBuildOutputTrajectoryTests.BuildTrajectory",
          "[ThunderAutoBuildOutputTrajectoryTests]") {
  const std::filesystem::path kTestOutputPath =
      GetTestOutputPath() / "BuildOutputTrajectoryTests_BuildTrajectory";
  std::filesystem::create_directory(kTestOutputPath);

  std::vector<std::string> actions = {"action1", "action2", "action3", "action4"};

  // Make a trajectory skeleton (2025 field).
  // This trajectory has a stop point in the middle, a rotation waypoint 25% of the way through, and a few
  // actions.

  ThunderAutoTrajectorySkeleton trajectory;
  {
    trajectory.setStartAction("action1");
    trajectory.setStartRotation(180.0_deg);

    ThunderAutoTrajectorySkeletonWaypoint waypoint1(
        Point2d(2_m, 5_m), CanonicalAngle(0_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 1.0));

    trajectory.appendPoint(waypoint1);

    trajectory.rotations().add(0.5, ThunderAutoTrajectoryRotation(CanonicalAngle(90_deg)));

    ThunderAutoTrajectorySkeletonWaypoint waypoint2(
        Point2d(3_m, 1.5_m), 0_mps, ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles(180_deg, 45_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 1.0));
    waypoint2.setStopRotation(90.0_deg);
    waypoint2.setStopAction("action1");

    trajectory.appendPoint(waypoint2);
    trajectory.actions().add(1.25, ThunderAutoTrajectoryAction("action3"));

    ThunderAutoTrajectorySkeletonWaypoint waypoint3(
        Point2d(6.0_m, 1.5_m), CanonicalAngle(-45_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 0.5));

    trajectory.appendPoint(waypoint3);

    trajectory.setEndAction("action4");
    trajectory.setEndRotation(180.0_deg);
  }

  // Low-res settings for testing.
  ThunderAutoOutputTrajectorySettings settings = {
      .lengthSamples = 50,
      .samplesPerMeter = 25,
  };

  // Build the trajectory.

  std::unique_ptr<ThunderAutoOutputTrajectory> outputTrajectory;
  REQUIRE_NOTHROW(outputTrajectory = BuildThunderAutoOutputTrajectory(trajectory, settings));
  REQUIRE(outputTrajectory != nullptr);

  // Export default properties to CSV.
  {
    const std::filesystem::path csvExportPath = kTestOutputPath / "simpleTrajectory_defaultProps.csv";
    ThunderAutoCSVExportProperties csvExportProps = ThunderAutoCSVExportProperties::Default();

    CSVExportThunderAutoOutputTrajectory(*outputTrajectory, actions, csvExportPath, csvExportProps);
  }

  // No header
  {
    const std::filesystem::path csvExportPath =
        kTestOutputPath / "simpleTrajectory_defaultProps_noHeader.csv";
    ThunderAutoCSVExportProperties csvExportProps = ThunderAutoCSVExportProperties::Default();
    csvExportProps.includeHeader = false;

    CSVExportThunderAutoOutputTrajectory(*outputTrajectory, actions, csvExportPath, csvExportProps);
  }

  // Export all properties to CSV.
  {
    const std::filesystem::path csvExportPath = kTestOutputPath / "simpleTrajectory_fullProps.csv";
    ThunderAutoCSVExportProperties csvExportProps = ThunderAutoCSVExportProperties::Full();

    CSVExportThunderAutoOutputTrajectory(*outputTrajectory, actions, csvExportPath, csvExportProps);
  }

  /**
   * I'm not adding checks to the output data for now... It's easy enough to verify manually in Excel whenever
   * build code gets changed.
   */
}

#define DOUBLE_TOLERANCE 1e-2

TEST_CASE("ThunderAutoBuildOutputTrajectoryTests.BuildSimpleTrajectory",
          "[ThunderAutoBuildOutputTrajectoryTests]") {
  std::filesystem::path projectPath = kTestResourcesPath / "ThunderAuto" / "SimpleTrajectory.thunderauto";

  std::unique_ptr<ThunderAutoProject> project;
  REQUIRE_NOTHROW(project = LoadThunderAutoProject(projectPath));
  REQUIRE(project != nullptr);

  // Don't care about settings - that's tested elsewhere.

  // Get the trajectory skeleton.

  const std::string trajectoryName = "MySimpleTrajectory";

  const ThunderAutoProjectState& state = project->state();
  REQUIRE(state.trajectories.contains(trajectoryName));

  const ThunderAutoTrajectorySkeleton& skeleton = state.trajectories.at(trajectoryName);

  // Build the trajectory.

  std::unique_ptr<ThunderAutoOutputTrajectory> trajectory;
  REQUIRE_NOTHROW(trajectory = BuildThunderAutoOutputTrajectory(skeleton, kHighResOutputTrajectorySettings));
  REQUIRE(trajectory != nullptr);

  CHECK_THAT(trajectory->totalTime.value(), WithinAbs(5.5, DOUBLE_TOLERANCE));

  // Start & end actions
  REQUIRE(trajectory->startAction == "StartAction");
  REQUIRE(trajectory->endAction == "EndAction");

  // Positioned action
  {
    REQUIRE(trajectory->actions.size() == 1UL);
    const auto& [time, name] = *trajectory->actions.begin();
    CHECK_THAT(time.value(), WithinAbs(1.75, DOUBLE_TOLERANCE));
    CHECK(name == "PositionedAction");
  }

  // Check states at various times.

  auto sample = [&trajectory](wpi::units::second_t time) {
    auto it = std::lower_bound(
        trajectory->points.begin(), trajectory->points.end(), time,
        [](const ThunderAutoOutputTrajectoryPoint& point, wpi::units::second_t t) { return point.time < t; });

    return it;
  };

  const wpi::math::Pose2d expectedStartPose(7.8_m, 6.7_m, wpi::math::Rotation2d(0_deg));

  // The start of the first segment.
  {
    auto it = sample(0.0_s);
    REQUIRE(it != trajectory->points.end());

    const ThunderAutoOutputTrajectoryPoint& point = *it;

    CHECK_THAT(point.time.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));

    CHECK_THAT(point.distance.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(point.position.x.value(), WithinAbs(expectedStartPose.X().value(), DOUBLE_TOLERANCE));
    CHECK_THAT(point.position.y.value(), WithinAbs(expectedStartPose.Y().value(), DOUBLE_TOLERANCE));
    CHECK_THAT(std::abs(point.rotation.degrees().value()),
               WithinAbs(expectedStartPose.Rotation().Degrees().value(), DOUBLE_TOLERANCE));

    CHECK_THAT(point.chassisSpeeds.vx.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(point.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));

    CHECK_THAT(point.linearVelocity.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(point.angularVelocity.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));

    CHECK_THAT(std::abs(point.heading.degrees().value()),
               WithinAbs(180, DOUBLE_TOLERANCE));  // -180 or +180, they're the same
  }

  // Acceleration
  {
    auto it = sample(0.5_s);
    REQUIRE(it != trajectory->points.end());

    const ThunderAutoOutputTrajectoryPoint& point = *it;

    CHECK_THAT(point.time.value(), WithinAbs(0.5, DOUBLE_TOLERANCE));

    wpi::math::Pose2d expectedPose =
        expectedStartPose + wpi::math::Transform2d(-0.25_m, 0_m, wpi::math::Rotation2d(0.0_rad));
    CHECK_THAT(point.distance.value(), WithinAbs(0.25, DOUBLE_TOLERANCE));
    CHECK_THAT(point.position.x.value(), WithinAbs(expectedPose.X().value(), DOUBLE_TOLERANCE));
    CHECK_THAT(point.position.y.value(), WithinAbs(expectedPose.Y().value(), DOUBLE_TOLERANCE));
    CHECK(std::abs(point.rotation.degrees().value()) > 0.0);  // Should be turning

    CHECK_THAT(point.chassisSpeeds.vx.value(),
               WithinAbs(-1.0, DOUBLE_TOLERANCE));  // Halfway to peak velocity
    CHECK_THAT(point.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));

    CHECK_THAT(point.linearVelocity.value(), WithinAbs(1.0, DOUBLE_TOLERANCE));  // Halfway to peak velocity
    CHECK(std::abs(point.angularVelocity.value()) > 0.0);                        // Should be turning

    CHECK_THAT(std::abs(point.heading.degrees().value()),
               WithinAbs(180, DOUBLE_TOLERANCE));  // -180 or +180, they're the same
  }

  // The center of the first segment.
  {
    auto it = sample(1.75_s);
    REQUIRE(it != trajectory->points.end());

    const ThunderAutoOutputTrajectoryPoint& point = *it;

    CHECK_THAT(point.time.value(), WithinAbs(1.75, DOUBLE_TOLERANCE));

    wpi::math::Pose2d expectedPose =
        expectedStartPose + wpi::math::Transform2d(-2.5_m, 0_m, wpi::math::Rotation2d(90_deg));
    CHECK_THAT(point.distance.value(), WithinAbs(2.5, DOUBLE_TOLERANCE));
    CHECK_THAT(point.position.x.value(), WithinAbs(expectedPose.X().value(), DOUBLE_TOLERANCE));
    CHECK_THAT(point.position.y.value(), WithinAbs(expectedPose.Y().value(), DOUBLE_TOLERANCE));
    CHECK_THAT(std::abs(point.rotation.degrees().value()),
               WithinAbs(expectedPose.Rotation().Degrees().value(),
                         0.5));  // Turning one way or the other, don't care

    CHECK_THAT(point.chassisSpeeds.vx.value(),
               WithinAbs(-2.0, DOUBLE_TOLERANCE));  // Peak (max configured) velocity
    CHECK_THAT(point.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));

    CHECK_THAT(point.linearVelocity.value(),
               WithinAbs(2.0, DOUBLE_TOLERANCE));          // Peak (max configured) velocity
    CHECK(std::abs(point.angularVelocity.value()) > 0.0);  // Should be turning

    CHECK_THAT(std::abs(point.heading.degrees().value()),
               WithinAbs(180, DOUBLE_TOLERANCE));  // -180 or +180, they're the same
  }
}

/**
 * A trajectory can start and end while the robot is moving.
 */
TEST_CASE("ThunderAutoBuildOutputTrajectoryTests.StartAndEndVelocityOverrides",
          "[ThunderAutoBuildOutputTrajectoryTests]") {
  using Waypoint = ThunderAutoTrajectorySkeletonWaypoint;

  // The robot moves 4 meters at a constant velocity of 2 m/s.
  ThunderAutoTrajectorySkeleton skeleton;
  for (const wpi::units::meter_t x : {1_m, 5_m}) {
    Waypoint waypoint(Point2d(x, 3_m), CanonicalAngle(0_deg), Waypoint::HeadingWeights(1.0, 1.0));
    waypoint.setMaxVelocityOverride(2_mps);
    skeleton.appendPoint(waypoint);
  }
  skeleton.settings().maxLinearVelocity = 2_mps;

  for (const auto& settings : {kPreviewOutputTrajectorySettings, kHighResOutputTrajectorySettings}) {
    const auto trajectory = BuildThunderAutoOutputTrajectory(skeleton, settings);
    REQUIRE(trajectory != nullptr);

    CHECK(trajectory->points.front().time == 0_s);
    CHECK_THAT(trajectory->points.front().linearVelocity.value(), WithinAbs(2.0, 1e-9));
    CHECK_THAT(trajectory->points.back().linearVelocity.value(), WithinAbs(2.0, 1e-9));
    CHECK_THAT(trajectory->totalTime.value(), WithinAbs(2.0, 1e-3));
  }
}
