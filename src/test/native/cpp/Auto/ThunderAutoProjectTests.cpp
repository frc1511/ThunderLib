#include <ThunderLibTests/ThunderLibTests.hpp>

#include <ThunderLib/Auto/ThunderAutoProject.hpp>

using namespace thunder;
using Catch::Matchers::WithinAbs;

#define DOUBLE_TOLERANCE 1e-2

TEST_CASE("ThunderAutoProjectTests.SimpleTrajectoryTest", "[ThunderAutoProjectTests]") {
  /**
   * Project with one trajectory, a simple L-shaped trajectory where the robot stops midway through, then
   * starts driving again. This trajectory has no constraints, so its straight lines should be ideal trapezoid
   * profiles that accenerate from 0 m/s to 2 m/s, cruise for a while, then decelerate back down to 0 m/s. The
   * robot will rotate 180 degrees during the first straightaway. There is a start action "StartAction", end
   * action "EndAction", stop action "StopAction", and positioned action "PositionedAction" at position 0.5.
   *
   * The project places the points at (7.8, 6.7), (2.8, 6.7), and (2.8, 4.7) relative to the corner of the
   * 17.55 x 8.08 m field. ThunderLib converts them to WPILib's coordinate system, which is relative to the
   * center of the field and rotated 180 degrees, so (7.8, 6.7) becomes (8.775 - 7.8, 4.04 - 6.7).
   */
  std::filesystem::path projectPath = kTestResourcesPath / "ThunderAuto" / "SimpleTrajectory.thunderauto";

  auto project = std::make_shared<ThunderAutoProject>(projectPath);
  REQUIRE(project != nullptr);
  REQUIRE(project->isLoaded());
  REQUIRE(project->getName() == "SimpleTrajectory");

  CHECK(project->getFieldSymmetry() == FieldSymmetry::ROTATIONAL);
  FieldDimensions fieldDimensions = project->getFieldDimensions();
  CHECK_THAT(fieldDimensions.length.value(), WithinAbs(8.08, DOUBLE_TOLERANCE));
  CHECK_THAT(fieldDimensions.width.value(), WithinAbs(17.55, DOUBLE_TOLERANCE));

  const std::string trajectoryName = "MySimpleTrajectory";

  REQUIRE(project->hasTrajectory(trajectoryName));
  auto trajectory = std::unique_ptr<ThunderAutoTrajectory>(project->getTrajectory(trajectoryName));
  REQUIRE(trajectory != nullptr);
  REQUIRE(trajectory->isValid());

  CHECK_THAT(trajectory->getDuration().value(), WithinAbs(5.5, DOUBLE_TOLERANCE));

  {
    const TrajectoryState initialState = trajectory->getInitialState();

    CHECK_THAT(initialState.time.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.pose.X().value(), WithinAbs(0.975, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.pose.Y().value(), WithinAbs(-2.66, DOUBLE_TOLERANCE));
    CHECK_THAT(std::abs(initialState.pose.Rotation().Degrees().value()), WithinAbs(180.0, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.chassisSpeeds.vx.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.chassisSpeeds.omega.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.linearVelocity.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(initialState.heading.Degrees().value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
  }

  {
    const TrajectoryState finalState = trajectory->getFinalState();

    CHECK_THAT(finalState.time.value(), WithinAbs(5.5, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.pose.X().value(), WithinAbs(5.975, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.pose.Y().value(), WithinAbs(-0.66, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.pose.Rotation().Degrees().value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.chassisSpeeds.vx.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.chassisSpeeds.omega.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.linearVelocity.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(finalState.heading.Degrees().value(), WithinAbs(90.0, DOUBLE_TOLERANCE));
  }

  // Stop point
  {
    const TrajectoryState stopState = trajectory->sample(3.5_s);

    CHECK_THAT(stopState.time.value(), WithinAbs(3.5, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.pose.X().value(), WithinAbs(5.975, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.pose.Y().value(), WithinAbs(-2.66, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.pose.Rotation().Degrees().value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.chassisSpeeds.vx.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.chassisSpeeds.omega.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.linearVelocity.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK_THAT(stopState.heading.Degrees().value(), WithinAbs(90.0, DOUBLE_TOLERANCE));

    const std::map<wpi::units::second_t, std::string>& stopActions = trajectory->getStopActions();
    REQUIRE(stopActions.size() == 1UL);
    const auto& [stopTime, stopActionName] = *stopActions.begin();
    CHECK_THAT(stopTime.value(), WithinAbs(3.5, DOUBLE_TOLERANCE));
    CHECK(stopActionName == "StopAction");
  }

  // Start & end actions
  CHECK(trajectory->getStartAction() == "StartAction");
  CHECK(trajectory->getEndAction() == "EndAction");

  // Positioned action
  {
    const std::multimap<wpi::units::second_t, std::string>& actions = trajectory->getActions();
    REQUIRE(actions.size() == 1UL);
    const auto& [time, name] = *actions.begin();
    CHECK_THAT(time.value(), WithinAbs(1.75, DOUBLE_TOLERANCE));
    CHECK(name == "PositionedAction");
  }

  /**
   * Check state at one point. No need for more since the same trajectory build gets tested more thoroughly in
   * ThunderLibCore's ThunderAutoBuildOutputTrajectoryTests suite.
   */
  {
    const TrajectoryState state = trajectory->sample(1.75_s);

    CHECK_THAT(state.time.value(), WithinAbs(1.75, DOUBLE_TOLERANCE));
    CHECK_THAT(state.pose.X().value(), WithinAbs(0.975 + 2.5, DOUBLE_TOLERANCE));
    CHECK_THAT(state.pose.Y().value(), WithinAbs(-2.66, DOUBLE_TOLERANCE));
    CHECK_THAT(std::abs(state.pose.Rotation().Degrees().value()), WithinAbs(90.0, 0.5));
    CHECK_THAT(state.chassisSpeeds.vx.value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
    CHECK_THAT(state.chassisSpeeds.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
    CHECK(std::abs(state.chassisSpeeds.omega.value()) > 0.0);
    CHECK_THAT(state.linearVelocity.value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
    CHECK_THAT(state.heading.Degrees().value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
  }
}
