#include <ThunderLibTests/ThunderLibTests.hpp>

#include <ThunderLib/Commands/ThunderAutoTrajectoryCommand.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/hal/DriverStationTypes.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <fstream>
#include <iterator>

using namespace thunder;
using Catch::Matchers::WithinAbs;

#define DOUBLE_TOLERANCE 1e-2

namespace {

struct CommandResult {
  wpi::math::Pose2d resetPose;

  // Midway through the first straightaway.
  wpi::math::ChassisVelocities velocities;
  TrajectoryRunnerProperties::DriveControllerInputData controllerData;
};

/**
 * Runs the start of the trajectory in the SimpleTrajectory project (see ThunderAutoProjectTests). The robot
 * always reports a rotation of zero, so the resulting robot-relative velocities are also field-relative.
 */
CommandResult RunSimpleTrajectory(const std::filesystem::path& projectPath,
                                  wpi::hal::AllianceStationID allianceStation) {
  HAL_Initialize();
  wpi::sim::DriverStationSim::SetDsAttached(true);
  wpi::sim::DriverStationSim::SetEnabled(true);
  wpi::sim::DriverStationSim::SetAllianceStationId(allianceStation);
  wpi::sim::DriverStationSim::NotifyNewData();
  wpi::sim::PauseTiming();

  auto project = std::make_shared<ThunderAutoProject>(projectPath);
  REQUIRE(project->isLoaded());

  CommandResult result;

  auto controller = std::make_shared<HolonomicDriveController>(
      wpi::math::PIDController(0.0, 0.0, 0.0), wpi::math::PIDController(0.0, 0.0, 0.0),
      wpi::math::ProfiledPIDController<wpi::units::radian>(0.0, 0.0, 0.0, {1_rad_per_s, 1_rad_per_s_sq}));

  TrajectoryRunnerProperties properties(
      []() { return wpi::math::Pose2d(); }, [&](const wpi::math::Pose2d& pose) { result.resetPose = pose; },
      [&](const wpi::math::ChassisVelocities& velocities,
          const TrajectoryRunnerProperties::DriveControllerInputData& controllerData) {
        result.velocities = velocities;
        result.controllerData = controllerData;
      },
      controller);

  ThunderAutoTrajectoryCommand command("MySimpleTrajectory", project, properties);
  REQUIRE(command.isValid());

  auto& scheduler = wpi::cmd::CommandScheduler::GetInstance();

  command.Initialize();
  scheduler.Run();    // Finish the start action
  command.Execute();  // Start following the trajectory

  wpi::sim::StepTiming(1.75_s);
  command.Execute();

  CommandResult midwayResult = result;

  command.End(true);
  scheduler.CancelAll();
  wpi::sim::ResumeTiming();

  return midwayResult;
}

const std::filesystem::path& GetRotationalProjectPath() {
  static const std::filesystem::path path =
      kTestResourcesPath / "ThunderAuto" / "SimpleTrajectory.thunderauto";
  return path;
}

/**
 * Makes a copy of the SimpleTrajectory project that uses the 2024 field, which is mirrored.
 */
std::filesystem::path MakeReflectionalProject() {
  std::ifstream input(GetRotationalProjectPath());
  std::string contents((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());

  const std::string oldField = "\"img\": \"2025\"";
  const size_t position = contents.find(oldField);
  REQUIRE(position != std::string::npos);
  contents.replace(position, oldField.size(), "\"img\": \"2024\"");

  std::filesystem::path path = GetTestOutputPath() / "Reflectional.thunderauto";
  std::ofstream(path) << contents;
  return path;
}

}  // namespace

TEST_CASE("ThunderAutoTrajectoryCommandTests.BlueAlliance", "[ThunderAutoTrajectoryCommandTests]") {
  const CommandResult result =
      RunSimpleTrajectory(GetRotationalProjectPath(), wpi::hal::AllianceStationID::BLUE_1);

  // Same as in the project, but in WPILib's coordinate system.
  CHECK_THAT(result.resetPose.X().value(), WithinAbs(0.975, DOUBLE_TOLERANCE));
  CHECK_THAT(result.resetPose.Y().value(), WithinAbs(-2.66, DOUBLE_TOLERANCE));
  CHECK_THAT(result.resetPose.Rotation().Cos(), WithinAbs(-1.0, DOUBLE_TOLERANCE));

  CHECK_THAT(result.controllerData.targetPose.X().value(), WithinAbs(3.475, DOUBLE_TOLERANCE));
  CHECK_THAT(result.controllerData.targetPose.Y().value(), WithinAbs(-2.66, DOUBLE_TOLERANCE));
  CHECK_THAT(result.controllerData.heading.cos(), WithinAbs(1.0, DOUBLE_TOLERANCE));
  CHECK_THAT(result.velocities.vx.value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(result.velocities.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
}

TEST_CASE("ThunderAutoTrajectoryCommandTests.RedAllianceRotational", "[ThunderAutoTrajectoryCommandTests]") {
  const CommandResult result =
      RunSimpleTrajectory(GetRotationalProjectPath(), wpi::hal::AllianceStationID::RED_1);

  CHECK_THAT(result.resetPose.X().value(), WithinAbs(-0.975, DOUBLE_TOLERANCE));
  CHECK_THAT(result.resetPose.Y().value(), WithinAbs(2.66, DOUBLE_TOLERANCE));
  CHECK_THAT(result.resetPose.Rotation().Cos(), WithinAbs(1.0, DOUBLE_TOLERANCE));

  CHECK_THAT(result.controllerData.targetPose.X().value(), WithinAbs(-3.475, DOUBLE_TOLERANCE));
  CHECK_THAT(result.controllerData.targetPose.Y().value(), WithinAbs(2.66, DOUBLE_TOLERANCE));
  CHECK_THAT(result.controllerData.heading.cos(), WithinAbs(-1.0, DOUBLE_TOLERANCE));
  CHECK_THAT(result.velocities.vx.value(), WithinAbs(-2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(result.velocities.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
}

TEST_CASE("ThunderAutoTrajectoryCommandTests.RedAllianceReflectional",
          "[ThunderAutoTrajectoryCommandTests]") {
  const std::filesystem::path projectPath = MakeReflectionalProject();

  const CommandResult blue = RunSimpleTrajectory(projectPath, wpi::hal::AllianceStationID::BLUE_1);
  const CommandResult red = RunSimpleTrajectory(projectPath, wpi::hal::AllianceStationID::RED_1);

  // Mirrored across the center line, so only X changes.
  CHECK(std::abs(blue.resetPose.X().value()) > 0.1);
  CHECK_THAT(red.resetPose.X().value(), WithinAbs(-blue.resetPose.X().value(), DOUBLE_TOLERANCE));
  CHECK_THAT(red.resetPose.Y().value(), WithinAbs(blue.resetPose.Y().value(), DOUBLE_TOLERANCE));
  CHECK_THAT(blue.resetPose.Rotation().Cos(), WithinAbs(-1.0, DOUBLE_TOLERANCE));
  CHECK_THAT(red.resetPose.Rotation().Cos(), WithinAbs(1.0, DOUBLE_TOLERANCE));

  CHECK_THAT(blue.velocities.vx.value(), WithinAbs(2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(red.velocities.vx.value(), WithinAbs(-2.0, DOUBLE_TOLERANCE));
  CHECK_THAT(red.velocities.vy.value(), WithinAbs(0.0, DOUBLE_TOLERANCE));
}
