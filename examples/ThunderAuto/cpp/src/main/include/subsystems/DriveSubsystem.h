#pragma once

// Modified version of Drivetrain class from WPILib SwerveBot example.

#include "Constants.h"
#include "SwerveModule.h"

#include <ThunderLib/Trajectory/TrajectoryRunnerProperties.hpp>
#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/hardware/imu/OnboardIMU.hpp>
#include <wpi/simulation/OnboardIMUSim.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/SwerveDriveKinematics.hpp>
#include <wpi/math/kinematics/SwerveDriveOdometry.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/smartdashboard/Field2d.hpp>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <ThunderLib/Trajectory/HolonomicDriveController.hpp>

class DriveSubsystem : public wpi::cmd::SubsystemBase {
 public:
  DriveSubsystem();

  /**
   * Will be called periodically whenever the CommandScheduler runs.
   */
  void Periodic() override;

  /**
   * Will be called periodically whenever the CommandScheduler runs during
   * simulation.
   */
  void SimulationPeriodic() override;

  /**
   * Gets the essential properties to run ThunderAuto trajectories on this
   * drivetrain.
   *
   * @return The ThunderTrajectoryRunnerProperties for this drivetrain.
   */
  const thunder::TrajectoryRunnerProperties& GetTrajectoryRunnerProperties();

  /**
   * Method to drive the robot using joystick info.
   *
   * When fieldRelative is true, xSpeed and ySpeed are relative to the field, from the perspective of the
   * current alliance station.
   *
   * @param xSpeed        Velocity along the x-axis. (Fwd is +)
   * @param ySpeed        Velocity along the y-axis. (Left is +)
   * @param rot           Angular velocity of the robot frame. (CCW is +)
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   */
  void Drive(wpi::units::meters_per_second_t xSpeed,
             wpi::units::meters_per_second_t ySpeed,
             wpi::units::radians_per_second_t rot,
             bool fieldRelative);

  wpi::math::Pose2d GetCurrentPose() const;

  void SetCurrentPose(const wpi::math::Pose2d& pose);

 private:
  void SetChassisVelocities(const wpi::math::ChassisVelocities& velocities);
  wpi::util::array<wpi::math::SwerveModulePosition, 4> GetModulePositions() const;

  void UpdateOdometry();
  void SendFeedback();

 private:
  wpi::math::Translation2d frontLeftLocation{+DriveConstants::kModuleSpacingX / 2.0,
                                             +DriveConstants::kModuleSpacingY / 2.0};
  wpi::math::Translation2d frontRightLocation{+DriveConstants::kModuleSpacingX / 2.0,
                                              -DriveConstants::kModuleSpacingY / 2.0};
  wpi::math::Translation2d backLeftLocation{-DriveConstants::kModuleSpacingX / 2.0,
                                            +DriveConstants::kModuleSpacingY / 2.0};
  wpi::math::Translation2d backRightLocation{-DriveConstants::kModuleSpacingX / 2.0,
                                             -DriveConstants::kModuleSpacingY / 2.0};

  SwerveModule frontLeft{
      DriveConstants::kFLDriveMotorChannel,      DriveConstants::kFLTurningMotorChannel,
      DriveConstants::kFLDriveEncoderChannelA,   DriveConstants::kFLDriveEncoderChannelB,
      DriveConstants::kFLTurningEncoderChannelA, DriveConstants::kFLTurningEncoderChannelB};

  SwerveModule frontRight{
      DriveConstants::kFRDriveMotorChannel,      DriveConstants::kFRTurningMotorChannel,
      DriveConstants::kFRDriveEncoderChannelA,   DriveConstants::kFRDriveEncoderChannelB,
      DriveConstants::kFRTurningEncoderChannelA, DriveConstants::kFRTurningEncoderChannelB};

  SwerveModule backLeft{DriveConstants::kBLDriveMotorChannel,      DriveConstants::kBLTurningMotorChannel,
                        DriveConstants::kBLDriveEncoderChannelA,   DriveConstants::kBLDriveEncoderChannelB,
                        DriveConstants::kBLTurningEncoderChannelA, DriveConstants::kBLTurningEncoderChannelB};

  SwerveModule backRight{
      DriveConstants::kBRDriveMotorChannel,      DriveConstants::kBRTurningMotorChannel,
      DriveConstants::kBRDriveEncoderChannelA,   DriveConstants::kBRDriveEncoderChannelB,
      DriveConstants::kBRTurningEncoderChannelA, DriveConstants::kBRTurningEncoderChannelB};

  wpi::OnboardIMU gyro{wpi::OnboardIMU::FLAT};
  wpi::sim::OnboardIMUSim gyroSim;
  wpi::units::radian_t simulatedYaw = 0_rad;

  wpi::math::SwerveDriveKinematics<4> kinematics{frontLeftLocation, frontRightLocation, backLeftLocation,
                                                 backRightLocation};

  wpi::math::SwerveDriveOdometry<4> odometry{kinematics, gyro.GetRotation2d(), GetModulePositions()};

  bool wasPoseSet = false;

  wpi::Field2d field;

  std::shared_ptr<thunder::HolonomicDriveController> holonomicDriveController =
      std::make_shared<thunder::HolonomicDriveController>(
          // X controller
          wpi::math::PIDController{3.25, 0.0, 0.0},
          // Y controller
          wpi::math::PIDController{3.25, 0.0, 0.0},
          // Theta controller
          wpi::math::ProfiledPIDController<wpi::units::radians>{
              8.0,
              0.0,
              0.0,
              // This profile is not important because ThunderAuto handles angular acceleration limits. You
              // should make sure these limits are >= those in ThunderAuto so they don't interfere.
              {DriveConstants::kMaxAngularVelocity, DriveConstants::kMaxAngularAcceleration}});

  const thunder::TrajectoryRunnerProperties trajectoryRunnerProperties{
      std::bind(&DriveSubsystem::GetCurrentPose, this),
      std::bind(&DriveSubsystem::SetCurrentPose, this, std::placeholders::_1),
      (thunder::TrajectoryRunnerProperties::SetSpeedsFunc)std::bind(&DriveSubsystem::SetChassisVelocities,
                                                                    this,
                                                                    std::placeholders::_1),
      holonomicDriveController};
};
