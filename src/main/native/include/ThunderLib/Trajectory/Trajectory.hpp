#pragma once

#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/length.hpp>

namespace thunder {

/**
 * Field symmetry changes how trajectories are modified based on the selected alliance color.
 *
 * NONE: The trajectory remains the same regardless of alliance color.
 * ROTATIONAL: On red, both X and Y coordinates are inverted. Rotations are flipped by 180.
 * REFLECTIONAL: On red, only the X coordinate is inverted. Rotations are flipped by 180
 */
enum FieldSymmetry {
  NONE,
  ROTATIONAL,    // Rotated 180 degrees, like 2022, 2025, and 2026.
  REFLECTIONAL,  // Mirrored across the center line, like 2023 and 2024.
};

struct FieldDimensions {
  wpi::units::meter_t width = 0_m;   // X
  wpi::units::meter_t length = 0_m;  // Y
};

/**
 * The state of the robot at a point in a trajectory.
 *
 * Positions and rotations use WPILib's field coordinate system: the origin is the center of the field, and +X
 * points toward the blue alliance wall. This is different from ThunderAuto, which shows positions measured
 * from the corner of the field.
 */
struct TrajectoryState {
  wpi::units::second_t time = 0_s;
  wpi::math::Pose2d pose;
  wpi::math::ChassisVelocities chassisSpeeds;  // Field-centric
  wpi::units::meters_per_second_t linearVelocity = 0.0_mps;
  wpi::math::Rotation2d heading;
};

class Trajectory {
 public:
  virtual ~Trajectory() = default;

  virtual bool isValid() const noexcept = 0;

  operator bool() const noexcept { return isValid(); }

  /**
   * Samples the trajectory at a specified time.
   *
   * @param time The time at which to sample the trajectory.
   * @return The state of the robot at the specified time.
   */
  virtual TrajectoryState sample(wpi::units::second_t time) const noexcept = 0;

  /**
   * Returns the duration of the trajectory.
   *
   * @return The duration.
   */
  virtual wpi::units::second_t getDuration() const noexcept = 0;

  /**
   * Returns the initial state of the robot.
   *
   * @return The initial state.
   */
  virtual TrajectoryState getInitialState() const noexcept = 0;

  /**
   * Returns the final state of the robot.
   *
   * @return The final state.
   */
  virtual TrajectoryState getFinalState() const noexcept = 0;

 protected:
  Trajectory() = default;
};

}  // namespace thunder
