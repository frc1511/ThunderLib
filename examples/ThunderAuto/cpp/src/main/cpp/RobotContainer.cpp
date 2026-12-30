// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include "commands/ExampleCommand.h"

#include <wpi/commands2/button/Trigger.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/driverstation/RobotState.hpp>

#include <cstdio>

RobotContainer::RobotContainer() {
  // Configure the button bindings
  ConfigureBindings();

  /**
   * Load the project saved as "ChargedUp.thunderauto" in the deploy directory.
   *
   * You can provide a path relative to the deploy directory, or an absolute path to a custom location.
   */
  autoProject = std::make_shared<thunder::ThunderAutoProject>("ChargedUp");

  /**
   * Register any action commands used by auto modes and trajectories in the project.
   *
   * If left unregistered, a None command will be used in its place.
   */
  autoProject->registerActionCommand("ScoreCone_High", wpi::cmd::Print("Scored Cone at High"));
  autoProject->registerActionCommand("ScoreCone_Middle", wpi::cmd::Print("Scored Cone at Middle"));
  autoProject->registerActionCommand(
      "ScoreCube_High",
      wpi::cmd::Print("Scoring Cube at High")
          .AndThen(wpi::cmd::Wait(0.5_s).RaceWith(wpi::cmd::Run([] { std::puts("Scoring..."); })))
          .AndThen(wpi::cmd::Print("Scored Cube at High")));

  autoProject->registerActionCommand("MoveArm_High", wpi::cmd::Print("Moving Arm to High")
                                                         .AndThen(wpi::cmd::Wait(0.5_s))
                                                         .AndThen(wpi::cmd::Print("Moved Arm to High")));

  autoProject->registerActionCommand("MoveArm_Middle", wpi::cmd::Print("Moving Arm to Middle")
                                                           .AndThen(wpi::cmd::Wait(0.5_s))
                                                           .AndThen(wpi::cmd::Print("Moved Arm to Middle")));

  autoProject->registerActionCommand("MoveArm_Low", wpi::cmd::Print("Moving Arm to Low")
                                                        .AndThen(wpi::cmd::Wait(0.5_s))
                                                        .AndThen(wpi::cmd::Print("Moved Arm to Low")));

  autoProject->registerActionCommand("ConeIntake_Start", wpi::cmd::Print("Cone Intake Started"));
  autoProject->registerActionCommand("ConeIntake_Stop", wpi::cmd::Print("Cone Intake Stopped"));

  autoProject->registerActionCommand("NotifyDone", wpi::cmd::Print("Notification Done"));

  /**
   * Register any conditions used by auto modes in the project.
   */
  autoProject->registerBooleanCondition("HasGamePiece", [] { return true; });

  /**
   * Create a sendable chooser at the dashboard location "Auto_Mode".
   *
   * This chooser will automatically re-publish when changes are made.
   */
  autoChooser = std::make_shared<thunder::ThunderAutoSendableChooser>("Auto_Mode");

  /**
   * To add items from the project to the chooser, we must first include the project as a "source".
   */
  autoChooser->includeProjectSource(autoProject);

  /**
   * Now we can add trajectories and auto modes from the project to the chooser by referencing the project's
   * name.
   */
  autoChooser->addAutoModeFromProject(autoProject->getName(), "Barrier_3GP");
  autoChooser->addTrajectoryFromProject(autoProject->getName(), "BarrierStart_To_GP1");
  // You can also add non-ThunderAuto commands if desired.
  autoChooser->addCustomCommand("Example Command", std::make_shared<ExampleCommand>(&exampleSubsystem));

  /**
   * Finally, give the auto chooser the drivetrain's trajectory runner properties so that it can construct
   * trajectory following commands.
   */
  autoChooser->setTrajectoryRunnerProperties(driveSubsystem.GetTrajectoryRunnerProperties());

  ////////////////////////////////////////////////////////////////////////////////

  /**
   * Load a second project.
   */
  autoProject2 = std::make_shared<thunder::ThunderAutoProject>("RapidReact");

  autoProject2->registerActionCommand(
      "ShootAll",
      wpi::cmd::Print("Shoot started")
          .AndThen(wpi::cmd::Wait(1.0_s).RaceWith(wpi::cmd::Run([] { std::puts("Shooting..."); })))
          .AndThen(wpi::cmd::Print("Shoot all cargo")));
  autoProject2->registerActionCommand("StartIntake", wpi::cmd::Print("Intake Started"));
  autoProject2->registerActionCommand("StopIntake", wpi::cmd::Print("Intake Stopped"));

  autoChooser->includeProjectSource(autoProject2);
  autoChooser->addTrajectoryFromProject(autoProject2->getName(), "Full5Cargo");
}

void RobotContainer::ConfigureBindings() {
  // Swerve drive
  driveSubsystem.SetDefaultCommand(wpi::cmd::Run(
      [this] {
        if (!wpi::RobotState::IsTeleop())
          return;

        const wpi::units::meters_per_second_t xSpeed =
            -wpi::math::ApplyDeadband(driverController.GetLeftY(), OperatorConstants::kDeadband) *
            DriveConstants::kMaxVelocity;

        const wpi::units::meters_per_second_t ySpeed =
            -wpi::math::ApplyDeadband(driverController.GetLeftX(), OperatorConstants::kDeadband) *
            DriveConstants::kMaxVelocity;

        const wpi::units::radians_per_second_t rot =
            -wpi::math::ApplyDeadband(driverController.GetRightX(), OperatorConstants::kDeadband) *
            DriveConstants::kMaxAngularVelocity;

        driveSubsystem.Drive(xSpeed, ySpeed, rot, fieldRelative);
      },
      {&driveSubsystem}));

  // Triangle button to toggle field-relative driving
  driverController.Triangle().ToggleOnTrue(wpi::cmd::RunOnce([this] { fieldRelative = !fieldRelative; }));
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return autoChooser->getSelectedCommand();
}
