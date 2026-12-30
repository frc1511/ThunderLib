#pragma once

#include <ThunderLibCore/Auto/ThunderAutoOutputTrajectory.hpp>
#include <string>
#include <map>
#include <memory>

namespace thunder::driver {

/**
 * A state in a trajectory, in WPILib's field coordinate system: the origin is the center of the field, +X
 * points toward the blue alliance wall, and +Y points to the left when facing +X.
 */
struct ThunderAutoTrajectoryState {
  wpi::units::second_t time = 0_s;
  wpi::math::Pose2d pose;
  wpi::math::ChassisVelocities chassisSpeeds;
  wpi::units::meters_per_second_t linearVelocity = 0.0_mps;
  wpi::math::Rotation2d heading;
};

/**
 * ThunderAuto projects use a different field coordinate system from the one used by WPILib since 2027: the
 * origin is the corner of the field to the right of the blue driver stations, and +X points away from the
 * blue alliance wall. This class converts everything that it returns to the WPILib coordinate system.
 */
class ThunderAutoTrajectory final {
 public:
  /**
   * @param trajectory The output trajectory, in ThunderAuto's field coordinate system.
   * @param fieldSize The size of the field that the trajectory was made for.
   */
  ThunderAutoTrajectory(std::shared_ptr<core::ThunderAutoOutputTrajectory> trajectory,
                        const core::Measurement2d& fieldSize) noexcept;
  ~ThunderAutoTrajectory();

  bool isValid() const noexcept;

  ThunderAutoTrajectoryState sample(wpi::units::second_t time) const noexcept;

  wpi::units::second_t getDuration() const noexcept;

  ThunderAutoTrajectoryState getInitialState() const noexcept;
  ThunderAutoTrajectoryState getFinalState() const noexcept;

  const std::string& getStartAction() const noexcept;
  const std::string& getEndAction() const noexcept;

  const std::map<wpi::units::second_t, std::string>& getStopActions() const noexcept;
  const std::multimap<wpi::units::second_t, std::string>& getActions() const noexcept;

 private:
  ThunderAutoTrajectoryState getState(size_t index) const noexcept;
  ThunderAutoTrajectoryState toState(const core::ThunderAutoOutputTrajectoryPoint& point) const noexcept;

 private:
  std::shared_ptr<core::ThunderAutoOutputTrajectory> m_trajectory;
  core::Measurement2d m_fieldSize;
};

}  // namespace thunder::driver
