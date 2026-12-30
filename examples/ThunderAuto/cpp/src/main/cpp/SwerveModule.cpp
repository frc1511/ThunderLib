#include "SwerveModule.h"

#include <numbers>

#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/framework/RobotBase.hpp>

SwerveModule::SwerveModule(const int driveMotorChannel,
                           const int turningMotorChannel,
                           const int driveEncoderChannelA,
                           const int driveEncoderChannelB,
                           const int turningEncoderChannelA,
                           const int turningEncoderChannelB)
    : driveMotor(driveMotorChannel),
      turningMotor(turningMotorChannel),
      driveEncoder(driveEncoderChannelA, driveEncoderChannelB),
      turningEncoder(turningEncoderChannelA, turningEncoderChannelB) {
  // Set the distance per pulse for the drive encoder. We can simply use the
  // distance traveled for one rotation of the wheel divided by the encoder
  // resolution.
  driveEncoder.SetDistancePerPulse(2 * std::numbers::pi * DriveConstants::kWheelRadius.value() /
                                   DriveConstants::kEncoderResolution);

  // Set the distance (in this case, angle) per pulse for the turning encoder.
  // This is the the angle through an entire rotation (2 * std::numbers::pi)
  // divided by the encoder resolution.
  turningEncoder.SetDistancePerPulse(2 * std::numbers::pi / DriveConstants::kEncoderResolution);

  // Limit the PID Controller's input range between -pi and pi and set the input
  // to be continuous.
  turningPIDController.EnableContinuousInput(-wpi::units::radian_t{std::numbers::pi},
                                             wpi::units::radian_t{std::numbers::pi});
}

wpi::math::SwerveModuleVelocity SwerveModule::GetVelocity() const {
  return {wpi::units::meters_per_second_t{driveEncoder.GetRate()},
          wpi::units::radian_t{turningEncoder.GetDistance()}};
}

wpi::math::SwerveModulePosition SwerveModule::GetPosition() const {
  return {wpi::units::meter_t{driveEncoder.GetDistance()},
          wpi::units::radian_t{turningEncoder.GetDistance()}};
}

void SwerveModule::SetDesiredVelocity(wpi::math::SwerveModuleVelocity desiredVelocity) {
  if (wpi::RobotBase::IsSimulation()) {
    SetDesiredVelocitySim(desiredVelocity);
  } else {
    SetDesiredVelocityReal(desiredVelocity);
  }
}

void SwerveModule::SetDesiredVelocityReal(wpi::math::SwerveModuleVelocity desiredVelocity) {
  wpi::math::Rotation2d encoderRotation{wpi::units::radian_t{turningEncoder.GetDistance()}};

  // Optimize the desired velocity to avoid spinning further than 90 degrees
  desiredVelocity = desiredVelocity.Optimize(encoderRotation);

  // Scale velocity by cosine of angle error. This scales down movement perpendicular to the desired direction
  // of travel that can occur when modules change directions. This results in smoother driving.
  desiredVelocity = desiredVelocity.CosineScale(encoderRotation);

  // Calculate the drive output from the drive PID controller.
  const wpi::units::volt_t driveOutput{
      drivePIDController.Calculate(driveEncoder.GetRate(), desiredVelocity.velocity.value())};

  const wpi::units::volt_t driveFeedforwardOutput = driveFeedforward.Calculate(desiredVelocity.velocity);

  // Calculate the turning motor output from the turning PID controller.
  const wpi::units::volt_t turnOutput{turningPIDController.Calculate(
      wpi::units::radian_t{turningEncoder.GetDistance()}, desiredVelocity.angle.Radians())};

  const wpi::units::volt_t turnFeedforwardOutput =
      turnFeedforward.Calculate(turningPIDController.GetSetpoint().velocity);

  // Set the motor outputs.
  driveMotor.SetVoltage(driveOutput + driveFeedforwardOutput);
  turningMotor.SetVoltage(turnOutput + turnFeedforwardOutput);
}

void SwerveModule::SetDesiredVelocitySim(wpi::math::SwerveModuleVelocity desiredVelocity) {
  wpi::math::Rotation2d encoderRotation{wpi::units::radian_t{turningEncoder.GetDistance()}};

  // Optimize the desired velocity to avoid spinning further than 90 degrees
  desiredVelocity = desiredVelocity.Optimize(encoderRotation);

  // Scale velocity by cosine of angle error. This scales down movement perpendicular to the desired direction
  // of travel that can occur when modules change directions. This results in smoother driving.
  desiredVelocity = desiredVelocity.CosineScale(encoderRotation);

  // Simulate setting the velocity and angle by directly setting the encoder values.
  driveEncoderSim.SetRate(desiredVelocity.velocity.value());
  driveEncoderSim.SetDistance(driveEncoder.GetDistance() +
                              desiredVelocity.velocity.value() * kPeriodicUpdateTime.value());
  turningEncoderSim.SetDistance(desiredVelocity.angle.Radians().value());
}
