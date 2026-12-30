#pragma once

// Modified version of SwerveModule class from WPILib SwerveBot example.

#include "Constants.h"

#include <wpi/hardware/rotation/QuadratureEncoder.hpp>
#include <wpi/simulation/QuadratureEncoderSim.hpp>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/controller/SimpleMotorFeedforward.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/drivers/motor/PWMSparkMax.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <numbers>

class SwerveModule {
 public:
  SwerveModule(int driveMotorChannel,
               int turningMotorChannel,
               int driveEncoderChannelA,
               int driveEncoderChannelB,
               int turningEncoderChannelA,
               int turningEncoderChannelB);

  wpi::math::SwerveModuleVelocity GetVelocity() const;
  wpi::math::SwerveModulePosition GetPosition() const;
  void SetDesiredVelocity(wpi::math::SwerveModuleVelocity velocity);

 private:
  void SetDesiredVelocityReal(wpi::math::SwerveModuleVelocity velocity);
  void SetDesiredVelocitySim(wpi::math::SwerveModuleVelocity velocity);

 private:
  wpi::PWMSparkMax driveMotor;
  wpi::PWMSparkMax turningMotor;

  wpi::QuadratureEncoder driveEncoder;
  wpi::QuadratureEncoder turningEncoder;

  wpi::sim::QuadratureEncoderSim driveEncoderSim{driveEncoder};
  wpi::sim::QuadratureEncoderSim turningEncoderSim{turningEncoder};

  wpi::math::PIDController drivePIDController{1.0, 0, 0};
  wpi::math::ProfiledPIDController<wpi::units::radians> turningPIDController{
      1.0,
      0.0,
      0.0,
      {DriveConstants::kModuleMaxTurningVelocity, DriveConstants::kModuleMaxTurningAcceleration}};

  wpi::math::SimpleMotorFeedforward<wpi::units::meters> driveFeedforward{1_V, 3_V / 1_mps};
  wpi::math::SimpleMotorFeedforward<wpi::units::radians> turnFeedforward{1_V, 0.5_V / 1_rad_per_s};
};
