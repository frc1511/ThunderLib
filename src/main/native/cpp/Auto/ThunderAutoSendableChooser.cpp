#include <ThunderLib/Auto/ThunderAutoSendableChooser.hpp>
#include <ThunderLibDriver/Auto/ThunderAutoSendableChooser.hpp>
#include <ThunderLib/Commands/ThunderAutoTrajectoryCommand.hpp>
#include <ThunderLib/Commands/ThunderAutoModeCommand.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/tunables/Tunables.hpp>
#include <functional>

namespace thunder {

namespace {

class ChooserUpdater final : public wpi::cmd::Subsystem {
  driver::ThunderAutoSendableChooser* m_chooser;

 public:
  explicit ChooserUpdater(driver::ThunderAutoSendableChooser* chooser) : m_chooser(chooser) {}

  void Periodic() override { m_chooser->processProjectUpdates(); }

  std::string GetName() const override { return "ThunderAutoSendableChooser"; }
};

}  // namespace

ThunderAutoSendableChooser::ThunderAutoSendableChooser() noexcept {
  m_handle = new driver::ThunderAutoSendableChooser(
      std::bind(&ThunderAutoSendableChooser::addChooserSelection, this, std::placeholders::_1),
      std::bind(&ThunderAutoSendableChooser::removeChooserSelection, this, std::placeholders::_1),
      std::bind(&ThunderAutoSendableChooser::publishChooser, this, std::placeholders::_1));
  m_chooser.AddDefault("Do Nothing", ThunderAutoSendableChooserSelection{});
}

ThunderAutoSendableChooser::ThunderAutoSendableChooser(std::string_view smartDashboardKey) noexcept {
  m_handle = new driver::ThunderAutoSendableChooser(
      std::bind(&ThunderAutoSendableChooser::addChooserSelection, this, std::placeholders::_1),
      std::bind(&ThunderAutoSendableChooser::removeChooserSelection, this, std::placeholders::_1),
      std::bind(&ThunderAutoSendableChooser::publishChooser, this, std::placeholders::_1), smartDashboardKey);
  m_chooser.AddDefault("Do Nothing", ThunderAutoSendableChooserSelection{});
}

ThunderAutoSendableChooser::ThunderAutoSendableChooser(const TrajectoryRunnerProperties& runnerProps) noexcept
    : ThunderAutoSendableChooser() {
  setTrajectoryRunnerProperties(runnerProps);
}

ThunderAutoSendableChooser::ThunderAutoSendableChooser(std::string_view smartDashboardKey,
                                                       const TrajectoryRunnerProperties& runnerProps) noexcept
    : ThunderAutoSendableChooser(smartDashboardKey) {
  setTrajectoryRunnerProperties(runnerProps);
}

ThunderAutoSendableChooser::~ThunderAutoSendableChooser() noexcept {
  m_updater.reset();
  delete m_handle;
}

void ThunderAutoSendableChooser::setTrajectoryRunnerProperties(
    const TrajectoryRunnerProperties& runnerProps) noexcept {
  m_runnerProps.emplace(runnerProps);
}

void ThunderAutoSendableChooser::publish(std::string_view smartDashboardKey) noexcept {
  m_handle->publish(smartDashboardKey);
}

void ThunderAutoSendableChooser::includeProjectSource(std::shared_ptr<ThunderAutoProject> project,
                                                      bool addAllAutoModes /*= false*/,
                                                      bool addAllTrajectories /*= false*/) noexcept {
  m_handle->includeProjectSource(project->getHandle(), addAllAutoModes, addAllTrajectories);
  m_includedProjects.emplace(project->getName(), std::move(project));

  if (!m_updater) {
    m_updater = std::make_unique<ChooserUpdater>(m_handle);
    wpi::cmd::CommandScheduler::GetInstance().RegisterSubsystem(m_updater.get());
  }
}

void ThunderAutoSendableChooser::addAllTrajectoriesFromProject(const std::string& projectName) noexcept {
  m_handle->addAllTrajectoriesFromProject(projectName);
}

void ThunderAutoSendableChooser::addAllAutoModesFromProject(const std::string& projectName) noexcept {
  m_handle->addAllAutoModesFromProject(projectName);
}

bool ThunderAutoSendableChooser::addTrajectoryFromProject(const std::string& projectName,
                                                          const std::string& trajectoryName) noexcept {
  return m_handle->addTrajectoryFromProject(projectName, trajectoryName);
}

bool ThunderAutoSendableChooser::addCustomCommand(const std::string& name,
                                                  wpi::cmd::CommandPtr command) noexcept {
  return addCustomCommand(name, std::shared_ptr<wpi::cmd::Command>(std::move(command).Unwrap()));
}

bool ThunderAutoSendableChooser::addCustomCommand(const std::string& name,
                                                  std::shared_ptr<wpi::cmd::Command> command) noexcept {
  bool result = m_handle->addCustomCommand(name);
  if (result) {
    m_customCommands[name] = std::move(command);
  }
  return result;
}

bool ThunderAutoSendableChooser::addAutoModeFromProject(const std::string& projectName,
                                                        const std::string& autoModeName) noexcept {
  return m_handle->addAutoModeFromProject(projectName, autoModeName);
}

wpi::cmd::CommandPtr ThunderAutoSendableChooser::getSelectedCommand() const noexcept {
  const ThunderAutoSendableChooserSelection selection = getSelected();

  using enum ThunderAutoSendableChooserSelectionType;
  if (selection.type == CUSTOM_COMMAND) {
    auto it = m_customCommands.find(selection.itemName);
    if (it != m_customCommands.end()) {
      std::shared_ptr<wpi::cmd::Command> sharedCommand = it->second;

      wpi::cmd::FunctionalCommand functionalCommand(
          [sharedCommand]() { sharedCommand->Initialize(); }, [sharedCommand]() { sharedCommand->Execute(); },
          [sharedCommand](bool interrupted) { sharedCommand->End(interrupted); },
          [sharedCommand]() { return sharedCommand->IsFinished(); });

      functionalCommand.AddRequirements(sharedCommand->GetRequirements());

      return std::move(functionalCommand).ToPtr();
    }
  } else if (selection.type != NONE && m_runnerProps.has_value()) {  // The rest require project lookup
    auto projectIt = m_includedProjects.find(selection.projectName);
    if (projectIt != m_includedProjects.end()) {
      std::shared_ptr<ThunderAutoProject> project = projectIt->second;

      if (selection.type == AUTO_MODE) {
        ThunderAutoModeCommand autoModeCommand(selection.itemName, project, m_runnerProps.value());
        return std::move(autoModeCommand).ToPtr();
      } else if (selection.type == TRAJECTORY) {
        ThunderAutoTrajectoryCommand trajectoryCommand(selection.itemName, project, m_runnerProps.value());
        return std::move(trajectoryCommand).ToPtr();
      }
    }
  }

  return wpi::cmd::None();
}

ThunderAutoSendableChooserSelection ThunderAutoSendableChooser::getSelected() const noexcept {
  m_handle->processProjectUpdates();
  return m_chooser.GetSelected();
}

driver::ThunderAutoSendableChooser* ThunderAutoSendableChooser::getHandle() noexcept {
  return m_handle;
}

const driver::ThunderAutoSendableChooser* ThunderAutoSendableChooser::getHandle() const noexcept {
  return m_handle;
}

void ThunderAutoSendableChooser::addChooserSelection(
    const driver::ThunderAutoSendableChooserSelection& selection) noexcept {
  m_chooser.Add(selection.itemName, convertChooserSelection(selection));
}

void ThunderAutoSendableChooser::removeChooserSelection(const std::string& itemName) noexcept {
  m_chooser.Remove(itemName);
}

void ThunderAutoSendableChooser::publishChooser(const std::string& key) noexcept {
  // Options that are added after publishing are updated automatically, so only publish once for each key.
  if (key == m_publishedKey)
    return;

  if (wpi::tunables::Publish(key, m_chooser)) {
    m_publishedKey = key;
  }
}

ThunderAutoSendableChooserSelection ThunderAutoSendableChooser::convertChooserSelection(
    const driver::ThunderAutoSendableChooserSelection& driverSelection) noexcept {
  ThunderAutoSendableChooserSelection selection;
  selection.type = static_cast<ThunderAutoSendableChooserSelectionType>(driverSelection.type);
  selection.projectName = driverSelection.projectName;
  selection.itemName = driverSelection.itemName;
  return selection;
}

}  // namespace thunder
