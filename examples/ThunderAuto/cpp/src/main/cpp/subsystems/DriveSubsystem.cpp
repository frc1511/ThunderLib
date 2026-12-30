#include "subsystems/DriveSubsystem.h"

#include <wpi/driverstation/MatchState.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/framework/RobotBase.hpp>

DriveSubsystem::DriveSubsystem() {
  gyro.ResetYaw();
}

void DriveSubsystem::Periodic() {
  UpdateOdometry();
  SendFeedback();
}

void DriveSubsystem::SimulationPeriodic() {}

const thunder::TrajectoryRunnerProperties& DriveSubsystem::GetTrajectoryRunnerProperties() {
  return trajectoryRunnerProperties;
}

void DriveSubsystem::Drive(wpi::units::meters_per_second_t xSpeed,
                           wpi::units::meters_per_second_t ySpeed,
                           wpi::units::radians_per_second_t rot,
                           bool fieldRelative) {
  wpi::math::ChassisVelocities velocities{xSpeed, ySpeed, rot};

  if (fieldRelative) {
    // The field's +X axis points toward the blue alliance wall, so invert the velocities when controlling
    // from the perspective of the blue driver station. For testing, keep normal when no auto mode was run yet
    // (pose was never set).
    if (wpi::MatchState::GetAlliance() != wpi::Alliance::RED && wasPoseSet) {
      velocities.vx = -velocities.vx;
      velocities.vy = -velocities.vy;
    }

    velocities = velocities.ToRobotRelative(GetCurrentPose().Rotation());
  }

  SetChassisVelocities(velocities.Discretize(kPeriodicUpdateTime));
}

wpi::math::Pose2d DriveSubsystem::GetCurrentPose() const {
  return odometry.GetPose();
}

void DriveSubsystem::SetCurrentPose(const wpi::math::Pose2d& pose) {
  odometry.ResetPosition(gyro.GetRotation2d(), GetModulePositions(), pose);

  // Important - reset controllers to prevent sudden jumps. ThunderLib does not do this for you.
  holonomicDriveController->GetXController().Reset();
  holonomicDriveController->GetYController().Reset();
  holonomicDriveController->GetThetaController().Reset(pose.Rotation().Radians());

  wasPoseSet = true;
}

void DriveSubsystem::SetChassisVelocities(const wpi::math::ChassisVelocities& velocities) {
  // In simulation, update the gyro angle based on the chassis angular velocity.
  if (wpi::RobotBase::IsSimulation()) {
    simulatedYaw += velocities.omega * kPeriodicUpdateTime;
    gyroSim.SetYaw(simulatedYaw);
  }

  auto [fl, fr, bl, br] = kinematics.DesaturateWheelVelocities(
      kinematics.ToSwerveModuleVelocities(velocities), DriveConstants::kMaxVelocity);

  frontLeft.SetDesiredVelocity(fl);
  frontRight.SetDesiredVelocity(fr);
  backLeft.SetDesiredVelocity(bl);
  backRight.SetDesiredVelocity(br);
}

wpi::util::array<wpi::math::SwerveModulePosition, 4> DriveSubsystem::GetModulePositions() const {
  return {frontLeft.GetPosition(), frontRight.GetPosition(), backLeft.GetPosition(), backRight.GetPosition()};
}

void DriveSubsystem::UpdateOdometry() {
  odometry.Update(gyro.GetRotation2d(), GetModulePositions());
}

void DriveSubsystem::SendFeedback() {
  field.SetRobotPose(odometry.GetPose());
  wpi::telemetry::Log("Field", field);
}
