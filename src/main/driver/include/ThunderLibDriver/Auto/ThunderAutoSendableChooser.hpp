#pragma once

#include <ThunderLibDriver/Auto/ThunderAutoProject.hpp>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace thunder::driver {

  enum class ThunderAutoSendableChooserSelectionType {
    NONE,
    AUTO_MODE,
    TRAJECTORY,
    CUSTOM_COMMAND,
  };

  struct ThunderAutoSendableChooserSelection {
    ThunderAutoSendableChooserSelectionType type = ThunderAutoSendableChooserSelectionType::NONE;
    std::string projectName;
    std::string itemName;
  };

class ThunderAutoSendableChooser {
 public:
  // We cannot use wpi::tunables::Selectable directly, so we need functions to change the choices in the
  // actual chooser. These are never called from the Network Tables thread, see processProjectUpdates().
  using AddChooserSelectionFunc = std::function<void(const ThunderAutoSendableChooserSelection&)>;
  using RemoveChooserSelectionFunc = std::function<void(const std::string& itemName)>;
  using PublishChooserFunc = std::function<void(const std::string& key)>;

  ThunderAutoSendableChooser(AddChooserSelectionFunc addChooserSelectionFunc,
                             RemoveChooserSelectionFunc removeChooserSelectionFunc,
                             PublishChooserFunc publishChooserFunc) noexcept;
  ThunderAutoSendableChooser(AddChooserSelectionFunc addChooserSelectionFunc,
                             RemoveChooserSelectionFunc removeChooserSelectionFunc,
                             PublishChooserFunc publishChooserFunc,
                             std::string_view smartDashboardKey) noexcept;

  ~ThunderAutoSendableChooser() noexcept;

  void publish(std::string_view smartDashboardKey) noexcept;

  void includeProjectSource(ThunderAutoProject* project,
                            bool addAllAutoModes,
                            bool addAllTrajectories) noexcept;

  void addAllTrajectoriesFromProject(const std::string& projectName) noexcept;
  void addAllAutoModesFromProject(const std::string& projectName) noexcept;

  bool addTrajectoryFromProject(const std::string& projectName, const std::string& trajectoryName) noexcept;
  bool addAutoModeFromProject(const std::string& projectName, const std::string& autoModeName) noexcept;

  bool addCustomCommand(const std::string& name) noexcept;

  /**
   * Makes the chooser match projects that were remotely updated since the last call.
   *
   * Remote updates are received on a Network Tables thread, but the chooser is used by the robot's main
   * thread (including by WPILib, to publish it). This must be called regularly from the main thread.
   */
  void processProjectUpdates() noexcept;

 private:
  bool addItem(const std::string& projectName,
               const std::string& itemName,
               ThunderAutoSendableChooserSelectionType type) noexcept;

  void republishIfNecessary() noexcept;

  // Called from the Network Tables thread.
  void projectWasUpdated(const std::string& projectName) noexcept;

  void updateItemsFromProject(const std::string& projectName) noexcept;

 private:
  AddChooserSelectionFunc m_addChooserSelectionFunc;
  RemoveChooserSelectionFunc m_removeChooserSelectionFunc;
  PublishChooserFunc m_publishChooserFunc;

  std::unordered_map<std::string, ThunderAutoSendableChooserSelection> m_choices;

  std::string m_smartDashboardKey;
  bool m_isPublished = false;

  struct ProjectSource {
    ThunderAutoProject* project = nullptr;
    size_t subscriberID = 0;
    // Items that were added by name. These stay here when they are removed from the project, so that they are
    // added to the chooser again if they come back.
    std::unordered_set<std::string> addedTrajectories;
    std::unordered_set<std::string> addedAutoModes;
    bool addAllAutoModes = false;
    bool addAllTrajectories = false;
  };

  std::unordered_map<std::string, ProjectSource> m_projectSources;

  std::unordered_set<std::string> m_updatedProjects;
  std::mutex m_updatedProjectsMutex;
};

}  // namespace thunder::driver
