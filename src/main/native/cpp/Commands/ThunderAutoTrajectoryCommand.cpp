#include <ThunderLib/Commands/ThunderAutoTrajectoryCommand.hpp>
#include <ThunderLibDriver/Logger.hpp>
#include <wpi/commands2/CommandScheduler.hpp>

namespace thunder {

ThunderAutoTrajectoryCommand::ThunderAutoTrajectoryCommand(const std::string& trajectoryName,
                                                           std::shared_ptr<ThunderAutoProject> project,
                                                           const TrajectoryRunnerProperties& properties,
                                                           bool shouldResetPose)
    : m_project(project), m_runnerProperties(properties), m_shouldResetPose(shouldResetPose) {
  if (m_project) {
    m_trajectory = project->getTrajectory(trajectoryName);

    if (!m_trajectory || !m_trajectory->isValid()) {
      ThunderLibLogger::Error(
          "[ThunderAutoTrajectoryCommand] Trajectory '{}' was not found in project '{}'. The command will do "
          "nothing.",
          trajectoryName, m_project->getName());
    }
  }

  if (!isValid())
    return;

  // Get start action command.
  {
    const std::string& startActionName = m_trajectory->getStartAction();
    if (!startActionName.empty()) {
      m_startActionCommand = m_project->getActionCommand(startActionName);
    }
  }

  // Get end action command.
  {
    const std::string& endActionName = m_trajectory->getEndAction();
    if (!endActionName.empty()) {
      m_endActionCommand = m_project->getActionCommand(endActionName);
    }
  }

  // Get stop action commands.
  {
    const std::map<wpi::units::time::second_t, std::string> stopActions = m_trajectory->getStopActions();

    for (const auto& [stopTime, actionName] : stopActions) {
      if (!actionName.empty()) {
        wpi::cmd::CommandPtr stopCommand = m_project->getActionCommand(actionName);
        m_stopActionCommands.push_back(StopActionCommand{stopTime, std::move(stopCommand)});
      }
    }
  }

  // Get positioned action commands.
  {
    const std::multimap<wpi::units::time::second_t, std::string>& actions = m_trajectory->getActions();

    for (const auto& [actionTime, actionName] : actions) {
      wpi::cmd::CommandPtr actionCommand = m_project->getActionCommand(actionName);
      m_positionedActionCommands.push_back(PositionedActionCommand{actionTime, std::move(actionCommand)});
    }
  }
}

bool ThunderAutoTrajectoryCommand::isValid() const {
  return m_project != nullptr && m_trajectory != nullptr && m_trajectory->isValid() &&
         m_runnerProperties.isValid();
}

void ThunderAutoTrajectoryCommand::Initialize() {
  if (!isValid())
    return;

  m_alliance = wpi::MatchState::GetAlliance();

  if (m_shouldResetPose && m_runnerProperties.resetPose) {
    wpi::math::Pose2d initialTrajectoryPose = m_trajectory->getInitialState().pose;

    wpi::math::Pose2d initialPose =
        flipPoseForAlliance(initialTrajectoryPose, m_alliance, m_project->getFieldSymmetry());

    m_runnerProperties.resetPose(initialPose);
  }

  beginStartAction();
}

void ThunderAutoTrajectoryCommand::Execute() {
  if (!isValid())
    return;

  switch (m_executionState) {
    using enum ExecutionState;
    case START_ACTIONS:
      executeStartAction();
      break;
    case FOLLOW_TRAJECTORY:
      executeFollowTrajectory();
      break;
    case STOPPED:
      executeStopped();
      break;
    case END_ACTIONS:
      executeEndAction();
      break;
    case FINISHED:
      break;
  }
}

void ThunderAutoTrajectoryCommand::End(bool interrupted) {
  if (!isValid())
    return;

  switch (m_executionState) {
    using enum ExecutionState;
    case START_ACTIONS:
      endStartAction(interrupted);
      break;
    case FOLLOW_TRAJECTORY:
      endFollowTrajectory(interrupted);
      break;
    case STOPPED:
      endStopped(interrupted);
      break;
    case END_ACTIONS:
      endEndAction(interrupted);
      break;
    case FINISHED:
      break;
  }

  m_executionState = ExecutionState::FINISHED;
}

bool ThunderAutoTrajectoryCommand::IsFinished() {
  if (!isValid())
    return true;

  return m_executionState == ExecutionState::FINISHED;
}

void ThunderAutoTrajectoryCommand::beginStartAction() {
  m_executionState = ExecutionState::START_ACTIONS;

  wpi::cmd::CommandScheduler::GetInstance().Schedule(m_startActionCommand);
}

void ThunderAutoTrajectoryCommand::executeStartAction() {
  if (!wpi::cmd::CommandScheduler::GetInstance().IsScheduled(m_startActionCommand)) {
    beginFollowTrajectory();
  }
}

void ThunderAutoTrajectoryCommand::endStartAction(bool interrupted) {
  wpi::cmd::CommandScheduler::GetInstance().Cancel(m_startActionCommand);
}

void ThunderAutoTrajectoryCommand::beginFollowTrajectory() {
  m_executionState = ExecutionState::FOLLOW_TRAJECTORY;

  m_timer.Reset();
  m_timer.Start();

  m_nextStop = m_stopActionCommands.begin();
  m_nextAction = m_positionedActionCommands.begin();
  m_runningActions.clear();
}

void ThunderAutoTrajectoryCommand::resumeFollowTrajectory() {
  m_executionState = ExecutionState::FOLLOW_TRAJECTORY;

  m_timer.Start();
}

void ThunderAutoTrajectoryCommand::executeFollowTrajectory() {
  wpi::units::second_t trajectoryTime = m_timer.Get();

  // Process stop points.

  if (m_nextStop != m_stopActionCommands.end()) {
    if (trajectoryTime >= m_nextStop->stopTime - 20_ms) {
      // Stop the robot.
      stopRobot();
      // Switch to the STOPPED state.
      beginStopped();
      return;
    }
  }

  // Process positioned actions.

  while ((m_nextAction != m_positionedActionCommands.end()) &&
         (trajectoryTime >= m_nextAction->actionTime - 20_ms)) {
    wpi::cmd::CommandScheduler::GetInstance().Schedule(m_nextAction->command);
    m_runningActions.push_back(m_nextAction);
    m_nextAction++;
  }

  std::list<PositionedActionIterator> doneRunningActions;
  for (const PositionedActionIterator& actionIt : m_runningActions) {
    const auto& [_, actionCommand] = *actionIt;

    if (!wpi::cmd::CommandScheduler::GetInstance().IsScheduled(actionCommand)) {
      doneRunningActions.push_back(actionIt);
    }
  }

  std::for_each(doneRunningActions.begin(), doneRunningActions.end(),
                [&](const PositionedActionIterator& it) { m_runningActions.remove(it); });

  // Check if trajectory is complete.

  if (trajectoryTime >= m_trajectory->getDuration()) {  // TODO: Wait for it to reach final position?
    // Stop the robot.
    stopRobot();
    // Begin the end action.
    beginEndAction();
    return;
  }

  // Drive the robot.

  TrajectoryState state = m_trajectory->sample(trajectoryTime);

  const FieldSymmetry fieldSymmetry = m_project->getFieldSymmetry();

  wpi::math::Pose2d currentPose = m_runnerProperties.getPose();
  wpi::math::Pose2d targetPose = flipPoseForAlliance(state.pose, m_alliance, fieldSymmetry);
  wpi::math::Rotation2d heading = flipAngleForAlliance(state.heading, m_alliance, fieldSymmetry);

  wpi::units::meters_per_second_t linearVelocity = state.linearVelocity;

  TrajectoryRunnerProperties::DriveControllerInputData controllerData{currentPose, targetPose, heading,
                                                                      linearVelocity};

  if (!m_runnerProperties.controller) {
    if (m_runnerProperties.control) {
      m_runnerProperties.control(controllerData);
    }
    return;
  }

  wpi::math::ChassisVelocities velocities = m_runnerProperties.controller->Calculate(
      currentPose, wpi::math::Pose2d(targetPose.Translation(), heading), linearVelocity,
      targetPose.Rotation());

  if (m_runnerProperties.setSpeeds) {
    m_runnerProperties.setSpeeds(velocities);
  } else if (m_runnerProperties.setSpeedsWithDiagnostics) {
    m_runnerProperties.setSpeedsWithDiagnostics(velocities, controllerData);
  }
}

void ThunderAutoTrajectoryCommand::endFollowTrajectory(bool interrupted) {
  // Stop the robot.
  stopRobot();

  cancelRunningActions();
}

void ThunderAutoTrajectoryCommand::cancelRunningActions() {
  for (const PositionedActionIterator& actionIt : m_runningActions) {
    const auto& [_, actionCommand] = *actionIt;
    wpi::cmd::CommandScheduler::GetInstance().Cancel(actionCommand);
  }
  m_runningActions.clear();
}

void ThunderAutoTrajectoryCommand::beginStopped() {
  m_executionState = ExecutionState::STOPPED;

  m_timer.Stop();

  wpi::cmd::CommandScheduler::GetInstance().Schedule(m_nextStop->command);
}

void ThunderAutoTrajectoryCommand::executeStopped() {
  const wpi::cmd::CommandPtr& stopActionCommand = m_nextStop->command;

  if (!wpi::cmd::CommandScheduler::GetInstance().IsScheduled(stopActionCommand)) {
    m_nextStop++;
    resumeFollowTrajectory();
  }
}

void ThunderAutoTrajectoryCommand::endStopped(bool interrupted) {
  wpi::cmd::CommandScheduler::GetInstance().Cancel(m_nextStop->command);

  cancelRunningActions();
}

void ThunderAutoTrajectoryCommand::beginEndAction() {
  m_executionState = ExecutionState::END_ACTIONS;

  wpi::cmd::CommandScheduler::GetInstance().Schedule(m_endActionCommand);
}

void ThunderAutoTrajectoryCommand::executeEndAction() {
  if (!wpi::cmd::CommandScheduler::GetInstance().IsScheduled(m_endActionCommand)) {
    m_executionState = ExecutionState::FINISHED;
  }
}

void ThunderAutoTrajectoryCommand::endEndAction(bool interrupted) {
  wpi::cmd::CommandScheduler::GetInstance().Cancel(m_endActionCommand);

  cancelRunningActions();
}

void ThunderAutoTrajectoryCommand::stopRobot() {
  if (m_runnerProperties.setSpeeds) {
    m_runnerProperties.setSpeeds(wpi::math::ChassisVelocities{});
  } else if (m_runnerProperties.setSpeedsWithDiagnostics) {
    m_runnerProperties.setSpeedsWithDiagnostics(wpi::math::ChassisVelocities{},
                                                TrajectoryRunnerProperties::DriveControllerInputData{});
  } else if (m_runnerProperties.stop) {
    m_runnerProperties.stop();
  }
}

CanonicalAngle ThunderAutoTrajectoryCommand::flipAngleForAlliance(CanonicalAngle originalAngle,
                                                                  std::optional<wpi::Alliance> alliance,
                                                                  FieldSymmetry fieldSymmetry) {
  bool isRed = alliance.has_value() && (alliance.value() == wpi::Alliance::RED);
  if (!isRed) {
    return originalAngle;
  }

  switch (fieldSymmetry) {
    using enum FieldSymmetry;
    case ROTATIONAL:
      return originalAngle + CanonicalAngle(180_deg);
    case REFLECTIONAL:
      return CanonicalAngle(180_deg) - originalAngle;
    case NONE:
    default:
      return originalAngle;
  }
}

wpi::math::Pose2d ThunderAutoTrajectoryCommand::flipPoseForAlliance(const wpi::math::Pose2d& originalPose,
                                                                    std::optional<wpi::Alliance> alliance,
                                                                    FieldSymmetry fieldSymmetry) {
  bool isRed = alliance.has_value() && (alliance.value() == wpi::Alliance::RED);
  if (!isRed) {
    return originalPose;
  }

  wpi::units::meter_t x = originalPose.X();
  wpi::units::meter_t y = originalPose.Y();

  // The origin is the center of the field, so each axis is flipped by negating it.
  switch (fieldSymmetry) {
    using enum FieldSymmetry;
    case NONE:
      break;
    case ROTATIONAL:
      x = -x;
      y = -y;
      break;
    case REFLECTIONAL:
      x = -x;
      break;
  }

  wpi::math::Rotation2d rotation = flipAngleForAlliance(originalPose.Rotation(), alliance, fieldSymmetry);

  wpi::math::Pose2d pose(x, y, rotation);
  return pose;
}

}  // namespace thunder
