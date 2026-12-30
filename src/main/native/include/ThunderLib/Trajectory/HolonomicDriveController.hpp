// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <utility>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/velocity.hpp>

namespace thunder {

/**
 * Ported from the WPILib 2026 class of the same name (frc::HolonomicDriveController), which was removed from
 * WPILib in 2027.
 *
 * This holonomic drive controller can be used to follow trajectories using a
 * holonomic drivetrain (i.e. swerve or mecanum). Holonomic trajectory following
 * is a much simpler problem to solve compared to skid-steer style drivetrains
 * because it is possible to individually control field-relative x, y, and
 * angular velocity.
 *
 * The holonomic drive controller takes in one PID controller for each
 * direction, field-relative x and y, and one profiled PID controller for the
 * angular direction. Because the heading dynamics are decoupled from
 * translations, users can specify a custom heading that the drivetrain should
 * point toward. This heading reference is profiled for smoothness.
 */
class HolonomicDriveController {
 public:
  /**
   * Constructs a holonomic drive controller.
   *
   * @param xController     A PID Controller to respond to error in the
   * field-relative x direction.
   * @param yController     A PID Controller to respond to error in the
   * field-relative y direction.
   * @param thetaController A profiled PID controller to respond to error in
   * angle.
   */
  constexpr HolonomicDriveController(
      wpi::math::PIDController xController, wpi::math::PIDController yController,
      wpi::math::ProfiledPIDController<wpi::units::radian> thetaController)
      : m_xController(std::move(xController)),
        m_yController(std::move(yController)),
        m_thetaController(std::move(thetaController)) {
    m_thetaController.EnableContinuousInput(0_deg, 360.0_deg);
  }

  constexpr HolonomicDriveController(const HolonomicDriveController&) = default;
  constexpr HolonomicDriveController& operator=(
      const HolonomicDriveController&) = default;
  constexpr HolonomicDriveController(HolonomicDriveController&&) = default;
  constexpr HolonomicDriveController& operator=(HolonomicDriveController&&) =
      default;

  /**
   * Returns true if the pose error is within tolerance of the reference.
   */
  constexpr bool AtReference() const {
    const auto& eTranslate = m_poseError.Translation();
    const auto& eRotate = m_rotationError;
    const auto& tolTranslate = m_poseTolerance.Translation();
    const auto& tolRotate = m_poseTolerance.Rotation();
    return wpi::units::math::abs(eTranslate.X()) < tolTranslate.X() &&
           wpi::units::math::abs(eTranslate.Y()) < tolTranslate.Y() &&
           wpi::units::math::abs(eRotate.Radians()) < tolRotate.Radians();
  }

  /**
   * Sets the pose error which is considered tolerable for use with
   * AtReference().
   *
   * @param tolerance Pose error which is tolerable.
   */
  constexpr void SetTolerance(const wpi::math::Pose2d& tolerance) {
    m_poseTolerance = tolerance;
  }

  /**
   * Returns the next output of the holonomic drive controller.
   *
   * @param currentPose The current pose, as measured by odometry or pose
   * estimator.
   * @param trajectoryPose The desired trajectory pose, as sampled for the
   * current timestep.
   * @param desiredLinearVelocity The desired linear velocity.
   * @param desiredHeading The desired heading.
   * @return The next output of the holonomic drive controller.
   */
  constexpr wpi::math::ChassisVelocities Calculate(
      const wpi::math::Pose2d& currentPose, const wpi::math::Pose2d& trajectoryPose,
      wpi::units::meters_per_second_t desiredLinearVelocity,
      const wpi::math::Rotation2d& desiredHeading) {
    // If this is the first run, then we need to reset the theta controller to
    // the current pose's heading.
    if (m_firstRun) {
      m_thetaController.Reset(currentPose.Rotation().Radians());
      m_firstRun = false;
    }

    // Calculate feedforward velocities (field-relative)
    auto xFF = desiredLinearVelocity * trajectoryPose.Rotation().Cos();
    auto yFF = desiredLinearVelocity * trajectoryPose.Rotation().Sin();
    auto thetaFF = wpi::units::radians_per_second_t{m_thetaController.Calculate(
        currentPose.Rotation().Radians(), desiredHeading.Radians())};

    m_poseError = trajectoryPose.RelativeTo(currentPose);
    m_rotationError = desiredHeading - currentPose.Rotation();

    if (!m_enabled) {
      return wpi::math::ChassisVelocities{xFF, yFF, thetaFF}.ToRobotRelative(currentPose.Rotation());
    }

    // Calculate feedback velocities (based on position error).
    auto xFeedback = wpi::units::meters_per_second_t{m_xController.Calculate(
        currentPose.X().value(), trajectoryPose.X().value())};
    auto yFeedback = wpi::units::meters_per_second_t{m_yController.Calculate(
        currentPose.Y().value(), trajectoryPose.Y().value())};

    // Return next output.
    return wpi::math::ChassisVelocities{
        xFF + xFeedback, yFF + yFeedback, thetaFF}.ToRobotRelative(currentPose.Rotation());
  }

  /**
   * Enables and disables the controller for troubleshooting purposes. When
   * Calculate() is called on a disabled controller, only feedforward values
   * are returned.
   *
   * @param enabled If the controller is enabled or not.
   */
  constexpr void SetEnabled(bool enabled) { m_enabled = enabled; }

  /**
   * Returns the X PIDController
   */
  constexpr wpi::math::PIDController& GetXController() { return m_xController; }

  /**
   * Returns the Y PIDController
   */
  constexpr wpi::math::PIDController& GetYController() { return m_yController; }

  /**
   * Returns the rotation ProfiledPIDController
   */
  constexpr wpi::math::ProfiledPIDController<wpi::units::radian>& GetThetaController() {
    return m_thetaController;
  }

 private:
  wpi::math::Pose2d m_poseError;
  wpi::math::Rotation2d m_rotationError;
  wpi::math::Pose2d m_poseTolerance;
  bool m_enabled = true;

  wpi::math::PIDController m_xController;
  wpi::math::PIDController m_yController;
  wpi::math::ProfiledPIDController<wpi::units::radian> m_thetaController;

  bool m_firstRun = true;
};

}  // namespace thunder
