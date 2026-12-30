#include <ThunderLibDriver/Auto/ThunderAutoSendableChooser.hpp>
#include <vector>
#include <string_view>

namespace thunder::driver {

ThunderAutoSendableChooser::ThunderAutoSendableChooser(AddChooserSelectionFunc addChooserSelectionFunc,
                                                       RemoveChooserSelectionFunc removeChooserSelectionFunc,
                                                       PublishChooserFunc publishChooserFunc) noexcept
    : m_addChooserSelectionFunc(addChooserSelectionFunc),
      m_removeChooserSelectionFunc(removeChooserSelectionFunc),
      m_publishChooserFunc(publishChooserFunc) {}

ThunderAutoSendableChooser::ThunderAutoSendableChooser(AddChooserSelectionFunc addChooserSelectionFunc,
                                                       RemoveChooserSelectionFunc removeChooserSelectionFunc,
                                                       PublishChooserFunc publishChooserFunc,
                                                       std::string_view smartDashboardKey) noexcept
    : ThunderAutoSendableChooser(addChooserSelectionFunc, removeChooserSelectionFunc, publishChooserFunc) {
  publish(smartDashboardKey);
}

ThunderAutoSendableChooser::~ThunderAutoSendableChooser() noexcept {
  for (auto& [name, source] : m_projectSources) {
    if (source.project != nullptr && source.subscriberID != 0) {
      source.project->unregisterRemoteUpdateSubscriber(source.subscriberID);
    }
  }
}

void ThunderAutoSendableChooser::publish(std::string_view smartDashboardKey) noexcept {
  m_isPublished = true;
  m_smartDashboardKey = smartDashboardKey;

  if (m_publishChooserFunc) {
    m_publishChooserFunc(m_smartDashboardKey);
  }
}

void ThunderAutoSendableChooser::republishIfNecessary() noexcept {
  if (m_isPublished) {
    if (m_publishChooserFunc) {
      m_publishChooserFunc(m_smartDashboardKey);
    }
  }
}

void ThunderAutoSendableChooser::includeProjectSource(ThunderAutoProject* project,
                                                      bool addAllAutoModes,
                                                      bool addAllTrajectories) noexcept {
  if (!project || !project->isLoaded()) {
    return;
  }

  std::string projectName = project->getName();

  if (m_projectSources.contains(projectName)) {
    return;
  }

  ProjectSource source;
  source.project = project;
  source.subscriberID =
      project->registerRemoteUpdateSubscriber([this, projectName]() { projectWasUpdated(projectName); });

  m_projectSources.emplace(projectName, source);

  if (addAllAutoModes) {
    addAllAutoModesFromProject(projectName);
  }
  if (addAllTrajectories) {
    addAllTrajectoriesFromProject(projectName);
  }
}

void ThunderAutoSendableChooser::addAllTrajectoriesFromProject(const std::string& projectName) noexcept {
  auto it = m_projectSources.find(projectName);
  if (it == m_projectSources.end()) {
    return;
  }

  ProjectSource& source = it->second;
  source.addAllTrajectories = true;

  const ThunderAutoProject* project = source.project;
  std::unordered_set<std::string> trajectories = project->getTrajectoryNames();

  for (const auto& trajectoryName : trajectories) {
    addTrajectoryFromProject(projectName, trajectoryName);
  }
}

void ThunderAutoSendableChooser::addAllAutoModesFromProject(const std::string& projectName) noexcept {
  auto it = m_projectSources.find(projectName);
  if (it == m_projectSources.end()) {
    return;
  }

  ProjectSource& source = it->second;
  source.addAllAutoModes = true;

  const ThunderAutoProject* project = source.project;
  std::unordered_set<std::string> autoModes = project->getAutoModeNames();

  for (const auto& autoModeName : autoModes) {
    addAutoModeFromProject(projectName, autoModeName);
  }
}

bool ThunderAutoSendableChooser::addTrajectoryFromProject(const std::string& projectName,
                                                          const std::string& trajectoryName) noexcept {
  auto it = m_projectSources.find(projectName);
  if (it == m_projectSources.end()) {
    return false;
  }

  ProjectSource& source = it->second;
  source.addedTrajectories.insert(trajectoryName);

  bool result = addItem(projectName, trajectoryName, ThunderAutoSendableChooserSelectionType::TRAJECTORY);
  if (result) {
    republishIfNecessary();
  }
  return result;
}

bool ThunderAutoSendableChooser::addAutoModeFromProject(const std::string& projectName,
                                                        const std::string& autoModeName) noexcept {
  auto it = m_projectSources.find(projectName);
  if (it == m_projectSources.end()) {
    return false;
  }

  ProjectSource& source = it->second;
  source.addedAutoModes.insert(autoModeName);

  bool result = addItem(projectName, autoModeName, ThunderAutoSendableChooserSelectionType::AUTO_MODE);
  if (result) {
    republishIfNecessary();
  }
  return result;
}

bool ThunderAutoSendableChooser::addCustomCommand(const std::string& name) noexcept {
  if (name.empty()) {
    return false;
  }

  bool result = addItem("", name, ThunderAutoSendableChooserSelectionType::CUSTOM_COMMAND);
  if (result) {
    republishIfNecessary();
  }
  return result;
}

bool ThunderAutoSendableChooser::addItem(const std::string& projectName,
                                         const std::string& itemName,
                                         ThunderAutoSendableChooserSelectionType type) noexcept {
  if (itemName == "Do Nothing") {  // Reserved
    return false;
  }

  auto it = m_choices.find(itemName);
  if (it != m_choices.end()) {
    // A different item type with the same name already exists in the chooser, so this item cannot be added.
    return it->second.projectName == projectName && it->second.type == type;
  }

  ThunderAutoSendableChooserSelection selection;
  selection.type = type;
  selection.projectName = projectName;
  selection.itemName = itemName;
  if (m_addChooserSelectionFunc) {
    m_addChooserSelectionFunc(selection);
  }
  m_choices[itemName] = selection;

  return true;
}

void ThunderAutoSendableChooser::projectWasUpdated(const std::string& projectName) noexcept {
  std::lock_guard<std::mutex> lk(m_updatedProjectsMutex);
  m_updatedProjects.insert(projectName);
}

void ThunderAutoSendableChooser::processProjectUpdates() noexcept {
  std::unordered_set<std::string> updatedProjects;
  {
    std::lock_guard<std::mutex> lk(m_updatedProjectsMutex);
    updatedProjects.swap(m_updatedProjects);
  }

  for (const std::string& projectName : updatedProjects) {
    updateItemsFromProject(projectName);
  }
}

void ThunderAutoSendableChooser::updateItemsFromProject(const std::string& projectName) noexcept {
  auto sourceIt = m_projectSources.find(projectName);
  if (sourceIt == m_projectSources.end()) {
    return;
  }

  const ProjectSource& source = sourceIt->second;
  const std::unordered_set<std::string> trajectories = source.project->getTrajectoryNames();
  const std::unordered_set<std::string> autoModes = source.project->getAutoModeNames();

  using enum ThunderAutoSendableChooserSelectionType;

  // Remove items that don't exist anymore. Do this first, because an item can only be added if its name isn't
  // used by another item.
  for (auto it = m_choices.begin(); it != m_choices.end();) {
    const auto& [itemName, selection] = *it;

    const bool wasRemoved = selection.projectName == projectName &&
                            ((selection.type == TRAJECTORY && !trajectories.contains(itemName)) ||
                             (selection.type == AUTO_MODE && !autoModes.contains(itemName)));
    if (!wasRemoved) {
      ++it;
      continue;
    }

    if (m_removeChooserSelectionFunc) {
      m_removeChooserSelectionFunc(itemName);
    }
    it = m_choices.erase(it);
  }

  for (const std::string& trajectoryName : trajectories) {
    if (source.addAllTrajectories || source.addedTrajectories.contains(trajectoryName)) {
      addItem(projectName, trajectoryName, TRAJECTORY);
    }
  }

  for (const std::string& autoModeName : autoModes) {
    if (source.addAllAutoModes || source.addedAutoModes.contains(autoModeName)) {
      addItem(projectName, autoModeName, AUTO_MODE);
    }
  }

  republishIfNecessary();
}

}  // namespace thunder::driver
