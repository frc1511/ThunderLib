// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/CommandDualShock4Controller.hpp>

#include "Constants.h"
#include "subsystems/ExampleSubsystem.h"
#include "subsystems/DriveSubsystem.h"

#include <ThunderLib/Auto/ThunderAutoProject.hpp>
#include <ThunderLib/Auto/ThunderAutoSendableChooser.hpp>

class RobotContainer {
 public:
  RobotContainer();

  wpi::cmd::CommandPtr GetAutonomousCommand();

 private:
  wpi::cmd::CommandDualShock4Controller driverController{OperatorConstants::kDriverControllerPort};

  ExampleSubsystem exampleSubsystem;
  DriveSubsystem driveSubsystem;

  bool fieldRelative = true;

  std::shared_ptr<thunder::ThunderAutoProject> autoProject;
  std::shared_ptr<thunder::ThunderAutoProject> autoProject2;
  std::shared_ptr<thunder::ThunderAutoSendableChooser> autoChooser;

  void ConfigureBindings();
};
