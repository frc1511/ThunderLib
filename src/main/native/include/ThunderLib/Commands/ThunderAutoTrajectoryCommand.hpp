#pragma once

#include <ThunderLib/Auto/ThunderAutoTrajectory.hpp>
#include <ThunderLib/Auto/ThunderAutoProject.hpp>
#include <ThunderLib/Trajectory/TrajectoryRunnerProperties.hpp>
#include <ThunderLib/Types/CanonicalAngle.hpp>
#include <wpi/commands2/Command.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/CommandHelper.hpp>
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/system/Timer.hpp>
#include <memory>
#include <optional>
#include <list>

namespace thunder {

/**
 * A command that follows a ThunderAuto Trajectory using the specified TrajectoryRunnerProperties.
 */
class ThunderAutoTrajectoryCommand
    : public wpi::cmd::CommandHelper<wpi::cmd::Command, ThunderAutoTrajectoryCommand> {
 public:
  /**
   * Constructs a ThunderAutoTrajectoryCommand.
   *
   * @param trajectoryName The name of the trajectory to follow.
   * @param project The ThunderAutoProject that contains the trajectory and any referenced actions.
   * @param properties The TrajectoryRunnerProperties to use for following the trajectory.
   * @param shouldResetPose Whether to reset the robot's pose at the start of the trajectory.
   */
  ThunderAutoTrajectoryCommand(const std::string& trajectoryName,
                               std::shared_ptr<ThunderAutoProject> project,
                               const TrajectoryRunnerProperties& properties,
                               bool shouldResetPose = true);

  bool isValid() const;

  explicit operator bool() const { return isValid(); }

  void Initialize() override;
  void Execute() override;
  void End(bool interrupted) override;
  bool IsFinished() override;

 private:
  std::unique_ptr<ThunderAutoTrajectory> m_trajectory;
  std::shared_ptr<ThunderAutoProject> m_project;
  TrajectoryRunnerProperties m_runnerProperties;
  bool m_shouldResetPose;

  wpi::Timer m_timer;

  std::optional<wpi::Alliance> m_alliance;  // Checked during initialization, not updated afterward

  enum class ExecutionState {
    START_ACTIONS,
    FOLLOW_TRAJECTORY,
    STOPPED,
    END_ACTIONS,
    FINISHED,
  };

  ExecutionState m_executionState = ExecutionState::START_ACTIONS;

  wpi::cmd::CommandPtr m_startActionCommand = wpi::cmd::None();
  wpi::cmd::CommandPtr m_endActionCommand = wpi::cmd::None();

  struct StopActionCommand {
    wpi::units::second_t stopTime;
    wpi::cmd::CommandPtr command;
  };

  std::list<StopActionCommand> m_stopActionCommands;
  using StopIterator = decltype(m_stopActionCommands)::const_iterator;
  StopIterator m_nextStop = m_stopActionCommands.end();

  struct PositionedActionCommand {
    wpi::units::second_t actionTime;
    wpi::cmd::CommandPtr command;
  };

  std::list<PositionedActionCommand> m_positionedActionCommands;
  using PositionedActionIterator = decltype(m_positionedActionCommands)::const_iterator;
  PositionedActionIterator m_nextAction = m_positionedActionCommands.end();

  std::list<PositionedActionIterator> m_runningActions;

 private:
  void beginStartAction();
  void executeStartAction();
  void endStartAction(bool interrupted);

  void beginFollowTrajectory();
  void resumeFollowTrajectory();
  void executeFollowTrajectory();
  void endFollowTrajectory(bool interrupted);
  void cancelRunningActions();

  void beginStopped();
  void executeStopped();
  void endStopped(bool interrupted);

  void beginEndAction();
  void executeEndAction();
  void endEndAction(bool interrupted);

  void stopRobot();

  static CanonicalAngle flipAngleForAlliance(CanonicalAngle originalAngle,
                                             std::optional<wpi::Alliance> alliance,
                                             FieldSymmetry fieldSymmetry);

  static wpi::math::Pose2d flipPoseForAlliance(const wpi::math::Pose2d& originalPose,
                                               std::optional<wpi::Alliance> alliance,
                                               FieldSymmetry fieldSymmetry);
};

}  // namespace thunder
