#include <ThunderLibCoreTests/ThunderLibCoreTests.hpp>

#include <ThunderLibCore/Auto/ThunderAutoProject.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#ifndef _WIN32
#include <sys/resource.h>
#include <csignal>
#endif

using namespace thunder::core;
using Catch::Matchers::WithinAbs;

#define DEFAULT_TOLERANCE 1e-6

static void CreateExampleProjectState(ThunderAutoProjectState& state) {
  // State

  // Actions
  {
    ThunderAutoAction action1(ThunderAutoActionType::COMMAND);
    state.addAction("action1", action1);

    ThunderAutoAction action2(ThunderAutoActionType::CONCURRENT_ACTION_GROUP, {"action1"});
    state.addAction("action2", action2);

    ThunderAutoAction action3(ThunderAutoActionType::CONCURRENT_ACTION_GROUP, {"action1", "action2"});
    state.addAction("action3", action3);
  }

  // Waypoint Links
  {
    state.waypointLinks.insert("link1");
    state.waypointLinks.insert("link2");
  }

  // Add some trajectories
  {
    ThunderAutoTrajectorySkeleton trajectory;

    ThunderAutoTrajectorySkeletonWaypoint waypoint1(
        Point2d(7.57_m, 7.0_m), CanonicalAngle(180_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 1.0));

    trajectory.appendPoint(waypoint1);

    ThunderAutoTrajectorySkeletonWaypoint waypoint2(
        Point2d(3.5_m, 6.5_m), CanonicalAngle(200_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.5, 1.0));

    trajectory.appendPoint(waypoint2);

    ThunderAutoTrajectorySkeletonWaypoint waypoint3(
        Point2d(2.0_m, 5.0_m), CanonicalAngle(240_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 0.5));
    waypoint3.setLinkName("link1");

    trajectory.appendPoint(waypoint3);

    trajectory.setStartRotation(0.0_deg);
    trajectory.setEndRotation(90.0_deg);

    state.trajectories["Trajectory1"] = trajectory;
  }
  {
    ThunderAutoTrajectorySkeleton trajectory;

    ThunderAutoTrajectorySkeletonWaypoint waypoint1(
        Point2d(2.0_m, 5.0_m), CanonicalAngle(0_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 1.0));
    waypoint1.setLinkName("link1");

    trajectory.appendPoint(waypoint1);

    ThunderAutoTrajectorySkeletonWaypoint waypoint2(
        Point2d(3.0_m, 1.5_m), CanonicalAngle(45_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 1.0));
    waypoint2.setStopped(true);
    waypoint2.setStopRotation(90_deg);
    waypoint2.setStopAction("action1");

    trajectory.appendPoint(waypoint2);

    ThunderAutoTrajectorySkeletonWaypoint waypoint3(
        Point2d(6.0_m, 1.5_m), CanonicalAngle(315_deg),
        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights(1.0, 0.5));

    trajectory.appendPoint(waypoint3);

    state.trajectories["Trajectory2"] = trajectory;
  }

  // Add an auto mode
  {
    // Trajectory step
    auto step1 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step1->trajectoryName = "Trajectory1";

    // Action step
    auto step2 = std::make_unique<ThunderAutoModeActionStep>();
    step2->actionName = "action1";

    // Trajectory step
    auto step3 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step3->trajectoryName = "Trajectory2";

    auto step4True = std::make_unique<ThunderAutoModeActionStep>();
    step4True->actionName = "action2";
    auto step4Else = std::make_unique<ThunderAutoModeActionStep>();
    step4Else->actionName = "action3";

    auto step4 = std::make_unique<ThunderAutoModeBoolBranchStep>();
    step4->conditionName = "booleanCondition1";
    step4->trueBranch.push_back(std::move(step4True));
    step4->elseBranch.push_back(std::move(step4Else));

    auto step5 = std::make_unique<ThunderAutoModeSwitchBranchStep>();

    auto step5Case1 = std::make_unique<ThunderAutoModeActionStep>();
    step5Case1->actionName = "action1";
    auto step5Case2 = std::make_unique<ThunderAutoModeActionStep>();
    step5Case2->actionName = "action2";
    auto step5Default = std::make_unique<ThunderAutoModeActionStep>();
    step5Default->actionName = "action3";

    step5->conditionName = "switchCondition1";
    step5->caseBranches[1].push_back(std::move(step5Case1));
    step5->caseBranches[2].push_back(std::move(step5Case2));
    step5->defaultBranch.push_back(std::move(step5Default));

    ThunderAutoMode autoMode;
    autoMode.steps.push_back(std::move(step1));
    autoMode.steps.push_back(std::move(step2));
    autoMode.steps.push_back(std::move(step3));
    autoMode.steps.push_back(std::move(step4));
    autoMode.steps.push_back(std::move(step5));

    state.autoModes["AutoMode1"] = autoMode;
  }
}

TEST_CASE("ThunderAutoProjectTests.SerializeAndDeserialize", "[ThunderAutoProjectTests]") {
  ThunderAutoProjectState state;
  CreateExampleProjectState(state);

  std::vector<uint8_t> data;

  REQUIRE_NOTHROW(data = SerializeThunderAutoProjectStateForTransmission(state));
  REQUIRE_FALSE(data.empty());

  ThunderAutoProjectStateDataHashes stateHashes;
  ThunderAutoProjectState deserializedState;

  REQUIRE_NOTHROW(stateHashes = DeserializeThunderAutoProjectStateFromTransmission(data, deserializedState));

  // Compare states (they are not identical since only essential data is serialized)
  {
    CHECK(deserializedState.autoModes == state.autoModes);
    CHECK(deserializedState.actions == state.actions);

    REQUIRE(deserializedState.trajectories.size() == state.trajectories.size());
    for (const auto& [trajectoryName, trajectory] : state.trajectories) {
      REQUIRE(deserializedState.trajectories.contains(trajectoryName));
      const ThunderAutoTrajectorySkeleton& deserializedTrajectory =
          deserializedState.trajectories.at(trajectoryName);

      CHECK(deserializedTrajectory.numPoints() == trajectory.numPoints());

      auto originalPointIt = trajectory.cbegin();
      auto deserializedPointIt = deserializedTrajectory.cbegin();
      for (; originalPointIt != trajectory.cend() && deserializedPointIt != deserializedTrajectory.cend();
           ++originalPointIt, ++deserializedPointIt) {
        CHECK(deserializedPointIt->position() == originalPointIt->position());
        CHECK(deserializedPointIt->headings() == originalPointIt->headings());
        CHECK(deserializedPointIt->headingWeights() == originalPointIt->headingWeights());
        CHECK(deserializedPointIt->maxVelocityOverride() == originalPointIt->maxVelocityOverride());
        if (deserializedPointIt->isStopped()) {
          CHECK(deserializedPointIt->stopRotation() == originalPointIt->stopRotation());
          CHECK(deserializedPointIt->stopAction() == originalPointIt->stopAction());
        }
        // Links are not serialized, so do not compare them.
      }
    }
  }

  // Verify hashes

  for (const auto& [trajectoryName, _] : state.trajectories) {
    CHECK(stateHashes.trajectoryHashes.contains(trajectoryName));
  }
  for (const auto& [autoModeName, _] : state.autoModes) {
    CHECK(stateHashes.autoModeHashes.contains(autoModeName));
  }
  CHECK(stateHashes.actionsHash != 0U);
}

static ThunderAutoProjectStateDataHashes GetTransmittedHashes(const ThunderAutoProjectState& state) {
  ThunderAutoProjectState deserializedState;
  return DeserializeThunderAutoProjectStateFromTransmission(
      SerializeThunderAutoProjectStateForTransmission(state), deserializedState);
}

TEST_CASE("ThunderAutoProjectTests.HashesDetectReordering", "[ThunderAutoProjectTests]") {
  ThunderAutoProjectState oldState;
  CreateExampleProjectState(oldState);
  oldState.addAction(
      "group", ThunderAutoAction(ThunderAutoActionType::SEQUENTIAL_ACTION_GROUP, {"action1", "action2"}));

  ThunderAutoProjectState newState = oldState;

  SECTION("Nothing changed") {
    const auto diff = GetTransmittedHashes(newState).diff(GetTransmittedHashes(oldState));
    CHECK_FALSE(diff.stateWasChanged);
  }

  SECTION("Auto mode steps") {
    auto& steps = newState.autoModes.at("AutoMode1").steps;
    REQUIRE(steps.size() >= 2);
    steps.splice(steps.begin(), steps, std::next(steps.begin()));

    const auto diff = GetTransmittedHashes(newState).diff(GetTransmittedHashes(oldState));
    CHECK(diff.stateWasChanged);
    CHECK(diff.updatedAutoModes == std::unordered_set<std::string>{"AutoMode1"});
    CHECK(diff.updatedTrajectories.empty());
    CHECK_FALSE(diff.actionsWereUpdated);
  }

  SECTION("Trajectory start and end rotations") {
    auto& trajectory = newState.trajectories.at("Trajectory1");
    const CanonicalAngle startRotation = trajectory.startRotation();
    trajectory.setStartRotation(trajectory.endRotation());
    trajectory.setEndRotation(startRotation);

    const auto diff = GetTransmittedHashes(newState).diff(GetTransmittedHashes(oldState));
    CHECK(diff.stateWasChanged);
    CHECK(diff.updatedTrajectories == std::unordered_set<std::string>{"Trajectory1"});
    CHECK(diff.updatedAutoModes.empty());
    CHECK_FALSE(diff.actionsWereUpdated);
  }

  SECTION("Trajectory point coordinates") {
    auto& point = newState.trajectories.at("Trajectory1").points().front();
    point.setPosition(Point2d(point.position().y, point.position().x));

    const auto diff = GetTransmittedHashes(newState).diff(GetTransmittedHashes(oldState));
    CHECK(diff.updatedTrajectories == std::unordered_set<std::string>{"Trajectory1"});
  }

  SECTION("Actions in a group") {
    newState = ThunderAutoProjectState();
    CreateExampleProjectState(newState);
    newState.addAction(
        "group", ThunderAutoAction(ThunderAutoActionType::SEQUENTIAL_ACTION_GROUP, {"action2", "action1"}));

    const auto diff = GetTransmittedHashes(newState).diff(GetTransmittedHashes(oldState));
    CHECK(diff.stateWasChanged);
    CHECK(diff.actionsWereUpdated);
    CHECK(diff.updatedTrajectories.empty());
    CHECK(diff.updatedAutoModes.empty());
  }
}

/**
 * Old versions of ThunderAuto send hashes that don't change when things are reordered, so the robot must not
 * rely on them.
 */
TEST_CASE("ThunderAutoProjectTests.SentHashesAreIgnored", "[ThunderAutoProjectTests]") {
  ThunderAutoProjectState state;
  CreateExampleProjectState(state);

  std::vector<uint8_t> data = SerializeThunderAutoProjectStateForTransmission(state);

  // The data ends with the actions hash (8 bytes), and a checksum (1 byte) of everything before it.
  std::vector<uint8_t> dataWithOtherHash = data;
  uint8_t& checksum = dataWithOtherHash.back();
  for (size_t i = data.size() - 9; i < data.size() - 1; i++) {
    checksum -= dataWithOtherHash[i];
    dataWithOtherHash[i] = 0;
  }

  ThunderAutoProjectState deserializedState1, deserializedState2;
  const auto hashes = DeserializeThunderAutoProjectStateFromTransmission(data, deserializedState1);
  auto otherHashes =
      DeserializeThunderAutoProjectStateFromTransmission(dataWithOtherHash, deserializedState2);

  CHECK(otherHashes.actionsHash == hashes.actionsHash);
  CHECK_FALSE(otherHashes.diff(hashes).stateWasChanged);
}

TEST_CASE("ThunderAutoProjectTests.SaveAndLoad", "[ThunderAutoProjectTests]") {
  const std::filesystem::path kTestOutputPath = GetTestOutputPath() / "ProjectTests_SaveAndLoad";
  std::filesystem::create_directory(kTestOutputPath);

  const std::filesystem::path projectSavePath = kTestOutputPath / "test.thunderauto";

  ThunderAutoProjectSettings settings;
  {
    settings.setProjectPath(projectSavePath);
    settings.fieldImage = ThunderAutoFieldImage(ThunderAutoBuiltinFieldImage::FIELD_2025);
    settings.driveController = DriveControllerType::HOLONOMIC;
    settings.robotSize = Measurement2d(0.8_m, 0.8_m);
  }

  ThunderAutoProjectState state;
  CreateExampleProjectState(state);

  REQUIRE_NOTHROW(SaveThunderAutoProject(settings, state));

  ThunderAutoProjectVersion loadedVersion;
  std::unique_ptr<ThunderAutoProject> loadedProject;
  REQUIRE_NOTHROW(loadedProject = LoadThunderAutoProject(projectSavePath, &loadedVersion));
  REQUIRE(loadedProject != nullptr);

  CHECK(loadedVersion.major == THUNDERAUTO_PROJECT_VERSION_MAJOR);
  CHECK(loadedVersion.minor == THUNDERAUTO_PROJECT_VERSION_MINOR);

  CHECK(loadedProject->settings() == settings);
  CHECK(loadedProject->state() == state);
}

TEST_CASE("ThunderAutoProjectTests.SaveAndLoadSettings", "[ThunderAutoProjectTests]") {
  const std::filesystem::path directory = GetTestOutputPath() / "ProjectTests_SaveAndLoadSettings";
  std::filesystem::create_directory(directory);

  // Everything is different from the default.
  ThunderAutoProjectSettings settings;
  settings.setProjectPath(directory / "test.thunderauto");
  settings.fieldImage = ThunderAutoFieldImage(ThunderAutoBuiltinFieldImage::FIELD_2023);
  settings.robotSize = Measurement2d(0.7_m, 0.9_m);
  settings.robotCornerRadius = 0.05_m;
  settings.autoSave = true;
  settings.autoCSVExport = true;

  REQUIRE_NOTHROW(SaveThunderAutoProject(settings, ThunderAutoProjectState()));

  std::unique_ptr<ThunderAutoProject> project;
  REQUIRE_NOTHROW(project = LoadThunderAutoProject(settings.projectPath));
  REQUIRE(project != nullptr);

  CHECK(project->settings().autoSave);
  CHECK(project->settings().autoCSVExport);
  CHECK(project->settings() == settings);
}

/**
 * The image isn't needed for anything except displaying the field, and usually doesn't exist on the robot.
 */
TEST_CASE("ThunderAutoProjectTests.LoadWithMissingFieldImage", "[ThunderAutoProjectTests]") {
  const std::filesystem::path directory = GetTestOutputPath() / "ProjectTests_MissingFieldImage";
  std::filesystem::create_directory(directory);

  ThunderAutoProjectSettings settings;
  settings.setProjectPath(directory / "test.thunderauto");
  settings.fieldImage = ThunderAutoFieldImage(directory / "missing.png", Vec2(0.1, 0.2), Vec2(0.8, 0.9),
                                              Measurement2d(16_m, 8_m));

  ThunderAutoProjectState state;
  CreateExampleProjectState(state);
  REQUIRE_NOTHROW(SaveThunderAutoProject(settings, state));

  std::unique_ptr<ThunderAutoProject> project;
  REQUIRE_NOTHROW(project = LoadThunderAutoProject(settings.projectPath));
  REQUIRE(project != nullptr);

  CHECK(project->settings() == settings);
  CHECK(project->state() == state);
}

static std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream file(path);
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

static ThunderAutoProjectSettings CreateSettingsForSaving(const std::string& directoryName) {
  const std::filesystem::path directory = GetTestOutputPath() / directoryName;
  std::filesystem::create_directory(directory);

  ThunderAutoProjectSettings settings;
  settings.setProjectPath(directory / "test.thunderauto");
  settings.fieldImage = ThunderAutoFieldImage(ThunderAutoBuiltinFieldImage::FIELD_2025);
  return settings;
}

static size_t CountFiles(const std::filesystem::path& directory) {
  return std::distance(std::filesystem::directory_iterator(directory), std::filesystem::directory_iterator());
}

TEST_CASE("ThunderAutoProjectTests.SaveReplacesExistingFile", "[ThunderAutoProjectTests]") {
  const ThunderAutoProjectSettings settings = CreateSettingsForSaving("ProjectTests_SaveReplaces");

  ThunderAutoProjectState state;
  CreateExampleProjectState(state);
  SaveThunderAutoProject(settings, state);

  state.addAction("action4", ThunderAutoAction(ThunderAutoActionType::COMMAND));
  SaveThunderAutoProject(settings, state);

  CHECK(LoadThunderAutoProject(settings.projectPath)->state() == state);
  CHECK(CountFiles(settings.projectPath.parent_path()) == 1);
}

TEST_CASE("ThunderAutoProjectTests.SaveKeepsFileWhenContentsAreInvalid", "[ThunderAutoProjectTests]") {
  const ThunderAutoProjectSettings settings = CreateSettingsForSaving("ProjectTests_SaveInvalid");

  ThunderAutoProjectState state;
  CreateExampleProjectState(state);
  SaveThunderAutoProject(settings, state);
  const std::string originalContents = ReadFile(settings.projectPath);

  // Not valid UTF-8, so it can't be converted to JSON.
  state.addAction("\xff", ThunderAutoAction(ThunderAutoActionType::COMMAND));
  CHECK_THROWS(SaveThunderAutoProject(settings, state));

  CHECK(ReadFile(settings.projectPath) == originalContents);
}

TEST_CASE("ThunderAutoProjectTests.SaveToMissingDirectoryThrows", "[ThunderAutoProjectTests]") {
  ThunderAutoProjectSettings settings;
  settings.setProjectPath(GetTestOutputPath() / "DoesNotExist" / "test.thunderauto");
  settings.fieldImage = ThunderAutoFieldImage(ThunderAutoBuiltinFieldImage::FIELD_2025);

  CHECK_THROWS_AS(SaveThunderAutoProject(settings, ThunderAutoProjectState()), ThunderError);
}

#ifndef _WIN32

/**
 * Limits how large files can get, which makes writes fail partway through like they do when the disk is full.
 */
class ScopedFileSizeLimit {
  rlimit m_oldLimit;
  void (*m_oldHandler)(int);

 public:
  explicit ScopedFileSizeLimit(rlim_t maxBytes) {
    m_oldHandler = std::signal(SIGXFSZ, SIG_IGN);
    getrlimit(RLIMIT_FSIZE, &m_oldLimit);
    rlimit newLimit = m_oldLimit;
    newLimit.rlim_cur = maxBytes;
    setrlimit(RLIMIT_FSIZE, &newLimit);
  }

  ~ScopedFileSizeLimit() {
    setrlimit(RLIMIT_FSIZE, &m_oldLimit);
    std::signal(SIGXFSZ, m_oldHandler);
  }
};

TEST_CASE("ThunderAutoProjectTests.SaveKeepsFileWhenDiskIsFull", "[ThunderAutoProjectTests]") {
  const ThunderAutoProjectSettings settings = CreateSettingsForSaving("ProjectTests_SaveDiskFull");

  ThunderAutoProjectState state;
  CreateExampleProjectState(state);
  SaveThunderAutoProject(settings, state);
  const std::string originalContents = ReadFile(settings.projectPath);
  REQUIRE(originalContents.size() > 100);

  state.addAction("action4", ThunderAutoAction(ThunderAutoActionType::COMMAND));

  std::string error;
  {
    ScopedFileSizeLimit limit(100);
    try {
      SaveThunderAutoProject(settings, state);
    } catch (const ThunderError& e) {
      error = e.message();
    }
  }

  CHECK_THAT(error, Catch::Matchers::ContainsSubstring("File too large"));
  CHECK(ReadFile(settings.projectPath) == originalContents);
  CHECK(CountFiles(settings.projectPath.parent_path()) == 1);
}

TEST_CASE("ThunderAutoProjectTests.SaveKeepsLinksAndPermissions", "[ThunderAutoProjectTests]") {
  using std::filesystem::perms;

  ThunderAutoProjectSettings settings = CreateSettingsForSaving("ProjectTests_SaveLink");
  const std::filesystem::path realPath = settings.projectPath;

  ThunderAutoProjectState state;
  CreateExampleProjectState(state);
  SaveThunderAutoProject(settings, state);

  const perms permissions = perms::owner_read | perms::owner_write | perms::group_read | perms::group_write;
  std::filesystem::permissions(realPath, permissions);

  const std::filesystem::path linkPath = realPath.parent_path() / "link.thunderauto";
  std::filesystem::create_symlink(realPath, linkPath);
  settings.setProjectPath(linkPath);

  state.addAction("action4", ThunderAutoAction(ThunderAutoActionType::COMMAND));
  SaveThunderAutoProject(settings, state);

  CHECK(std::filesystem::is_symlink(linkPath));
  CHECK(LoadThunderAutoProject(realPath)->state() == state);
  CHECK(std::filesystem::status(realPath).permissions() == permissions);
}

#endif

/**
 * Test loading a legacy ThunderAuto project file (2024+2025 format). Verify that ThunderLibCore reads and
 * converts all its data correctly.
 */
TEST_CASE("ThunderAutoProjectTests.LoadPre2026Project", "[ThunderAutoProjectTests]") {
  std::filesystem::path projectPath = kTestResourcesPath / "ThunderAuto" / "Pre2026.thunderauto";

  std::unique_ptr<ThunderAutoProject> project;
  REQUIRE_NOTHROW(project = LoadThunderAutoProject(projectPath));
  REQUIRE(project != nullptr);

  //
  // Verify settings
  //

  ThunderAutoProjectSettings& settings = project->settings();
  CHECK(settings.projectPath == projectPath);
  CHECK(settings.directory == projectPath.parent_path());
  CHECK(settings.name == "Pre2026");

  // Field Image
  {
    ThunderAutoFieldImage& fieldImage = settings.fieldImage;
    REQUIRE(fieldImage.type() == ThunderAutoFieldImageType::BUILTIN);
    REQUIRE_NOTHROW(fieldImage.builtinImage());
    CHECK(fieldImage.builtinImage() == ThunderAutoBuiltinFieldImage::FIELD_2025);

    Measurement2d fieldSize = fieldImage.fieldSize();
    CHECK_THAT(fieldSize.x(), WithinAbs(17.548249, DEFAULT_TOLERANCE));
    CHECK_THAT(fieldSize.y(), WithinAbs(8.077200, DEFAULT_TOLERANCE));

    Rect fieldBounds = fieldImage.imageFieldBounds();
    CHECK_THAT(fieldBounds.min.x, WithinAbs(0.0795935557, DEFAULT_TOLERANCE));
    CHECK_THAT(fieldBounds.min.y, WithinAbs(0.1139555361, DEFAULT_TOLERANCE));
    CHECK_THAT(fieldBounds.max.x, WithinAbs(1.0 - 0.0795935557, DEFAULT_TOLERANCE));
    CHECK_THAT(fieldBounds.max.y, WithinAbs(1.0 - 0.1139555361, DEFAULT_TOLERANCE));
  }

  CHECK(settings.driveController == DriveControllerType::HOLONOMIC);

  Measurement2d robotSize = settings.robotSize;
  CHECK_THAT(robotSize.x(), WithinAbs(0.8, DEFAULT_TOLERANCE));
  CHECK_THAT(robotSize.y(), WithinAbs(0.8, DEFAULT_TOLERANCE));

  CHECK(settings.autoSave == true);
  CHECK(settings.autoCSVExport == false);

  CHECK(settings.csvExportProps.time == true);
  CHECK(settings.csvExportProps.position == true);
  CHECK(settings.csvExportProps.linearVelocity == true);
  CHECK(settings.csvExportProps.componentVelocities == false);
  CHECK(settings.csvExportProps.heading == false);
  CHECK(settings.csvExportProps.rotation == true);
  CHECK(settings.csvExportProps.angularVelocity == false);
  CHECK(settings.csvExportProps.actionsBitField == true);
  CHECK(settings.csvExportProps.distance == false);
  CHECK(settings.csvExportProps.curvature == false);
  CHECK(settings.csvExportProps.centripetalAcceleration == false);

  //
  // Verify state
  //

  ThunderAutoProjectState& state = project->state();

  // Trajectories
  {
    std::map<std::string, ThunderAutoTrajectorySkeleton>& trajectories = state.trajectories;
    CHECK(trajectories.size() == 2U);

    // Trajectory1
    {
      REQUIRE(trajectories.contains("Trajectory1"));
      const ThunderAutoTrajectorySkeleton& trajectory = trajectories.at("Trajectory1");

      REQUIRE(trajectory.numPoints() == 3U);

      ThunderAutoTrajectorySkeleton::const_iterator pointIt = trajectory.cbegin();
      // Point 1
      {
        Point2d position = pointIt->position();
        CHECK_THAT(position.x(), WithinAbs(7.57, DEFAULT_TOLERANCE));
        CHECK_THAT(position.y(), WithinAbs(7.0, DEFAULT_TOLERANCE));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles headings = pointIt->headings();
        CHECK(headings.outgoingAngle() == CanonicalAngle(180_deg));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights headingWeights = pointIt->headingWeights();
        CHECK_THAT(headingWeights.outgoingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));

        CHECK_FALSE(pointIt->isStopped());

        CHECK_FALSE(pointIt->isLinked());

        CHECK_FALSE(pointIt->isEditorLocked());
      }

      ++pointIt;

      // Point 2
      {
        Point2d position = pointIt->position();
        CHECK_THAT(position.x(), WithinAbs(3.5, DEFAULT_TOLERANCE));
        CHECK_THAT(position.y(), WithinAbs(6.5, DEFAULT_TOLERANCE));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles headings = pointIt->headings();
        CHECK(headings.incomingAngle() == CanonicalAngle(25_deg));
        CHECK(headings.outgoingAngle() == CanonicalAngle(205_deg));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights headingWeights = pointIt->headingWeights();
        CHECK_THAT(headingWeights.incomingWeight(), WithinAbs(1.5, DEFAULT_TOLERANCE));
        CHECK_THAT(headingWeights.outgoingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));

        CHECK_FALSE(pointIt->isStopped());

        CHECK_FALSE(pointIt->isLinked());

        CHECK(pointIt->isEditorLocked());
      }

      ++pointIt;

      // Point 3
      {
        Point2d position = pointIt->position();
        CHECK_THAT(position.x(), WithinAbs(2.0, DEFAULT_TOLERANCE));
        CHECK_THAT(position.y(), WithinAbs(5.0, DEFAULT_TOLERANCE));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles headings = pointIt->headings();
        CHECK(headings.incomingAngle() == CanonicalAngle(60_deg));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights headingWeights = pointIt->headingWeights();
        CHECK_THAT(headingWeights.incomingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));

        CHECK_FALSE(pointIt->isStopped());

        CHECK(pointIt->isLinked());
        CHECK(pointIt->linkName() == "MyLink1");

        CHECK_FALSE(pointIt->isEditorLocked());
      }

      // Actions
      {
        CHECK_FALSE(trajectory.hasStartAction());

        const ThunderAutoPositionedTrajectoryItemList<ThunderAutoTrajectoryAction>& actions =
            trajectory.actions();
        REQUIRE(actions.size() == 1U);

        auto actionIt = actions.cbegin();
        {
          CHECK_THAT(actionIt->first, WithinAbs(1.0, DEFAULT_TOLERANCE));  // position

          ThunderAutoTrajectoryAction action("Action1", false);
          CHECK(actionIt->second == action);  // action
        }

        CHECK_FALSE(trajectory.hasEndAction());
      }

      // Rotations
      {
        CHECK(trajectory.startRotation() == CanonicalAngle(180_deg));

        const ThunderAutoPositionedTrajectoryItemList<ThunderAutoTrajectoryRotation>& rotations =
            trajectory.rotations();
        REQUIRE(rotations.size() == 1U);

        auto rotationIt = rotations.cbegin();
        {
          CHECK_THAT(rotationIt->first, WithinAbs(0.65, DEFAULT_TOLERANCE));  // position

          ThunderAutoTrajectoryRotation rotation(CanonicalAngle(90_deg), false);
          CHECK(rotationIt->second == rotation);  // angle
        }

        CHECK(trajectory.endRotation() == CanonicalAngle(0_deg));
      }
    }

    // Trajectory2
    {
      REQUIRE(trajectories.contains("Trajectory2"));
      const ThunderAutoTrajectorySkeleton& trajectory = trajectories.at("Trajectory2");

      REQUIRE(trajectory.numPoints() == 3U);

      ThunderAutoTrajectorySkeleton::const_iterator pointIt = trajectory.cbegin();
      // Point 1
      {
        Point2d position = pointIt->position();
        CHECK_THAT(position.x(), WithinAbs(2.0, DEFAULT_TOLERANCE));
        CHECK_THAT(position.y(), WithinAbs(5.0, DEFAULT_TOLERANCE));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles headings = pointIt->headings();
        CHECK(headings.outgoingAngle() == CanonicalAngle(0_deg));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights headingWeights = pointIt->headingWeights();
        CHECK_THAT(headingWeights.outgoingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));

        CHECK_FALSE(pointIt->isStopped());

        CHECK(pointIt->isLinked());
        CHECK(pointIt->linkName() == "MyLink1");

        CHECK_FALSE(pointIt->isEditorLocked());
      }

      ++pointIt;

      // Point 2
      {
        Point2d position = pointIt->position();
        CHECK_THAT(position.x(), WithinAbs(3.0, DEFAULT_TOLERANCE));
        CHECK_THAT(position.y(), WithinAbs(1.5, DEFAULT_TOLERANCE));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles headings = pointIt->headings();
        CHECK(headings.incomingAngle() == CanonicalAngle(180_deg));
        CHECK(headings.outgoingAngle() == CanonicalAngle(45_deg));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights headingWeights = pointIt->headingWeights();
        CHECK_THAT(headingWeights.incomingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));
        CHECK_THAT(headingWeights.outgoingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));

        CHECK(pointIt->isStopped());
        CHECK(pointIt->stopRotation() == CanonicalAngle(90_deg));

        CHECK_FALSE(pointIt->isLinked());

        CHECK_FALSE(pointIt->isEditorLocked());
      }

      ++pointIt;

      // Point 3
      {
        Point2d position = pointIt->position();
        CHECK_THAT(position.x(), WithinAbs(6.0, DEFAULT_TOLERANCE));
        CHECK_THAT(position.y(), WithinAbs(1.5, DEFAULT_TOLERANCE));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingAngles headings = pointIt->headings();
        CHECK(headings.incomingAngle() == CanonicalAngle(135_deg));

        ThunderAutoTrajectorySkeletonWaypoint::HeadingWeights headingWeights = pointIt->headingWeights();
        CHECK_THAT(headingWeights.incomingWeight(), WithinAbs(1.0, DEFAULT_TOLERANCE));

        CHECK_FALSE(pointIt->isStopped());

        CHECK_FALSE(pointIt->isLinked());

        CHECK_FALSE(pointIt->isEditorLocked());
      }

      // Actions
      {
        CHECK_FALSE(trajectory.hasStartAction());

        const ThunderAutoPositionedTrajectoryItemList<ThunderAutoTrajectoryAction>& actions =
            trajectory.actions();
        REQUIRE(actions.size() == 2U);

        auto actionIt = actions.cbegin();
        {
          CHECK_THAT(actionIt->first, WithinAbs(1.0, DEFAULT_TOLERANCE));  // position

          ThunderAutoTrajectoryAction action("Action1", false);
          CHECK(actionIt->second == action);  // action
        }
        ++actionIt;
        {
          CHECK_THAT(actionIt->first, WithinAbs(1.0, DEFAULT_TOLERANCE));  // position

          ThunderAutoTrajectoryAction action("Action2", false);
          CHECK(actionIt->second == action);  // action
        }

        CHECK(trajectory.hasEndAction());
        CHECK(trajectory.endAction() == "Action2");
      }

      // Rotations
      {
        CHECK(trajectory.startRotation() == CanonicalAngle(0_deg));

        const ThunderAutoPositionedTrajectoryItemList<ThunderAutoTrajectoryRotation>& rotations =
            trajectory.rotations();
        /**
         * The waypoint rotation should not be converted to a rotation target because the waypoint is a "stop"
         * waypoint, so the new waypoint's stop rotation should be set instead.
         */
        REQUIRE(rotations.empty());

        CHECK(trajectory.endRotation() == CanonicalAngle(0_deg));
      }
    }
  }

  CHECK(state.autoModes.empty());  // Auto Modes shouldn't exist. They were added in 2026

  CHECK(state.actions.size() == 2U);
  CHECK(state.actions.contains("Action1"));
  CHECK(state.actions.contains("Action2"));

  CHECK(state.waypointLinks.size() == 1U);
  CHECK(state.waypointLinks.contains("MyLink1"));

  //  ThunderAutoEditorState defaultEditorState;
  //  CHECK(state.editorState == defaultEditorState);
}
