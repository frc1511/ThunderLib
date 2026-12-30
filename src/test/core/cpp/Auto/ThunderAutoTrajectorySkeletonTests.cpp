#include <ThunderLibCoreTests/ThunderLibCoreTests.hpp>

#include <ThunderLibCore/Auto/ThunderAutoOutputTrajectory.hpp>
#include <ThunderLibCore/Auto/ThunderAutoTrajectorySkeleton.hpp>
#include <iterator>

using namespace thunder::core;
using Catch::Matchers::WithinAbs;

using Waypoint = ThunderAutoTrajectorySkeletonWaypoint;

static ThunderAutoTrajectorySkeleton CreateTrajectory() {
  ThunderAutoTrajectorySkeleton trajectory;
  trajectory.appendPoint(Waypoint(Point2d(2_m, 2_m), CanonicalAngle(20_deg), {1.0, 1.2}));
  trajectory.appendPoint(Waypoint(Point2d(5_m, 4_m), CanonicalAngle(-30_deg), {0.8, 1.5}));
  trajectory.appendPoint(Waypoint(Point2d(8_m, 3_m), CanonicalAngle(70_deg), {1.1, 0.7}));

  trajectory.setStartRotation(10_deg);
  trajectory.setEndRotation(90_deg);
  trajectory.setStartAction("StartAction");
  trajectory.setEndAction("EndAction");
  trajectory.setStartBehaviorLinkName("StartLink");
  trajectory.setEndBehaviorLinkName("EndLink");

  trajectory.rotations().add(0.25, ThunderAutoTrajectoryRotation(45_deg, true));
  trajectory.actions().add(0.5, ThunderAutoTrajectoryAction("A"));
  trajectory.actions().add(1.75, ThunderAutoTrajectoryAction("B", true));
  return trajectory;
}

TEST_CASE("ThunderAutoTrajectorySkeletonTests.ReverseDirection", "[ThunderAutoTrajectorySkeletonTests]") {
  const ThunderAutoTrajectorySkeleton original = CreateTrajectory();

  ThunderAutoTrajectorySkeleton reversed = original;
  reversed.reverseDirection();

  CHECK(reversed.startRotation() == original.endRotation());
  CHECK(reversed.endRotation() == original.startRotation());
  CHECK(reversed.startAction() == "EndAction");
  CHECK(reversed.endAction() == "StartAction");
  CHECK(reversed.startBehaviorLinkName() == "EndLink");
  CHECK(reversed.endBehaviorLinkName() == "StartLink");

  REQUIRE(reversed.numPoints() == 3);
  CHECK(reversed.getPoint(0).position() == original.getPoint(2).position());
  CHECK(reversed.getPoint(1).position() == original.getPoint(1).position());
  CHECK(reversed.getPoint(2).position() == original.getPoint(0).position());

  REQUIRE(reversed.rotations().size() == 1);
  CHECK_THAT(reversed.rotations().begin()->first, WithinAbs(1.75, 1e-9));
  CHECK(reversed.getRotation(0) == original.getRotation(0));

  REQUIRE(reversed.actions().size() == 2);
  CHECK_THAT(reversed.actions().begin()->first, WithinAbs(0.25, 1e-9));
  CHECK(reversed.getAction(0) == original.getAction(1));
  CHECK_THAT(std::next(reversed.actions().begin())->first, WithinAbs(1.5, 1e-9));
  CHECK(reversed.getAction(1) == original.getAction(0));

  // Everything must still be in the same place on the field.
  const auto originalOutput = BuildThunderAutoOutputTrajectory(original, kHighResOutputTrajectorySettings);
  const auto reversedOutput = BuildThunderAutoOutputTrajectory(reversed, kHighResOutputTrajectorySettings);

  auto positionOnField = [](const ThunderAutoOutputTrajectory& output, double position) {
    return output.points.at(output.trajectoryPositionToPointIndex(position)).position;
  };
  for (double position = 0.0; position <= 2.0; position += 0.125) {
    INFO("Position: " << position);
    const Point2d originalPosition = positionOnField(*originalOutput, position);
    const Point2d reversedPosition = positionOnField(*reversedOutput, 2.0 - position);
    CHECK(originalPosition.distanceTo(reversedPosition) < 0.05_m);
  }
}

/**
 * The calculated length of sharply curved paths depends on the direction.
 */
TEST_CASE("ThunderAutoTrajectorySkeletonTests.ReverseDirectionWithSharpCurves",
          "[ThunderAutoTrajectorySkeletonTests]") {
  for (int angle = -180; angle < 180; angle += 15) {
    for (double weight : {0.3, 1.0, 2.5}) {
      INFO("Angle: " << angle << ", weight: " << weight);

      const wpi::units::degree_t angleUnits(angle);
      ThunderAutoTrajectorySkeleton trajectory;
      trajectory.appendPoint(Waypoint(Point2d(2_m, 2_m), CanonicalAngle(angleUnits), {weight, weight}));
      trajectory.appendPoint(
          Waypoint(Point2d(3_m, 2.5_m), CanonicalAngle(angleUnits * 2.0), {weight, 2.8 - weight}));
      trajectory.appendPoint(Waypoint(Point2d(3_m, 4_m), CanonicalAngle(-angleUnits), {weight, weight}));
      trajectory.rotations().add(0.75, ThunderAutoTrajectoryRotation(45_deg));

      const ThunderAutoTrajectorySkeleton original = trajectory;
      REQUIRE_NOTHROW(trajectory.reverseDirection());
      CHECK_THAT(trajectory.rotations().begin()->first, WithinAbs(1.25, 1e-9));

      REQUIRE_NOTHROW(trajectory.reverseDirection());
      CHECK(trajectory.rotations() == original.rotations());
    }
  }
}
