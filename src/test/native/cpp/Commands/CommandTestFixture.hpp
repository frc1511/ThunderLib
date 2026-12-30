#pragma once

#include <ThunderLibTests/ThunderLibTests.hpp>

#include <ThunderLib/Auto/ThunderAutoProject.hpp>
#include <ThunderLib/Trajectory/TrajectoryRunnerProperties.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <memory>
#include <string>
#include <vector>

/**
 * Runs commands from the Commands project in an enabled, simulated robot with simulated time.
 *
 * The project has:
 * - Actions "A" and "B", and "Group", which runs them in sequence.
 * - Trajectory "WithStop": like the one in the SimpleTrajectory project (see ThunderAutoProjectTests), with
 *   action "Positioned" at 1.75 seconds, stop action "Stop" at 3.5 seconds, and end action "End".
 * - Auto mode "TwoSteps", which runs "A" and then "B".
 */
class CommandTestFixture {
 protected:
  std::shared_ptr<thunder::ThunderAutoProject> project;

  int numPoseResets = 0;

  // Everything that the actions did, in order.
  std::vector<std::string> log;

  const thunder::TrajectoryRunnerProperties properties{
      []() { return wpi::math::Pose2d(); },
      [this](const wpi::math::Pose2d&) { numPoseResets++; },
      [](const wpi::math::ChassisVelocities&) {},
      std::make_shared<thunder::HolonomicDriveController>(
          wpi::math::PIDController(0.0, 0.0, 0.0),
          wpi::math::PIDController(0.0, 0.0, 0.0),
          wpi::math::ProfiledPIDController<wpi::units::radian>(0.0, 0.0, 0.0, {1_rad_per_s, 1_rad_per_s_sq})),
  };

  CommandTestFixture() {
    HAL_Initialize();
    wpi::sim::DriverStationSim::SetDsAttached(true);
    wpi::sim::DriverStationSim::SetEnabled(true);
    wpi::sim::DriverStationSim::NotifyNewData();
    wpi::sim::PauseTiming();

    project = std::make_shared<thunder::ThunderAutoProject>(kTestResourcesPath / "ThunderAuto" /
                                                            "Commands.thunderauto");
    project->disableRemoteUpdates();
    REQUIRE(project->isLoaded());
  }

  ~CommandTestFixture() {
    wpi::cmd::CommandScheduler::GetInstance().CancelAll();
    wpi::sim::ResumeTiming();
  }

  /**
   * Registers an action that logs when it starts and ends.
   */
  void registerLoggedAction(const std::string& name, bool endsImmediately) {
    project->registerActionCommand(
        name, wpi::cmd::FunctionalCommand([this, name]() { log.push_back(name + " start"); }, []() {},
                                          [this, name](bool) { log.push_back(name + " end"); },
                                          [endsImmediately]() { return endsImmediately; })
                  .ToPtr());
  }

  void runFor(wpi::units::second_t time) {
    for (wpi::units::second_t elapsed = 0_s; elapsed < time; elapsed += 20_ms) {
      wpi::cmd::CommandScheduler::GetInstance().Run();
      wpi::sim::StepTiming(20_ms);
    }
  }
};
