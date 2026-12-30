#include <ThunderLibDriverTests/ThunderLibDriverTests.hpp>

#include <ThunderLibDriver/Auto/ThunderAutoProject.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/simulation/DriverStationSim.hpp>
#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace thunder;
using namespace std::chrono_literals;

using StringSet = std::unordered_set<std::string>;

/**
 * Remote updates must never be applied while the robot is enabled or connected to the FMS.
 *
 * This takes more than 10 seconds because projects ignore remote updates for that long after they are
 * created.
 */
TEST_CASE("ThunderAutoProjectRemoteUpdateTests.OnlyAcceptedWhenSafe",
          "[ThunderAutoProjectRemoteUpdateTests]") {
  using wpi::sim::DriverStationSim;

  constexpr unsigned int kPort = 15110;

  const std::filesystem::path projectPath =
      kTestResourcesPath / "ThunderAuto" / "SimpleTrajectory.thunderauto";

  HAL_Initialize();
  DriverStationSim::SetDsAttached(true);

  auto robotInstance = wpi::nt::NetworkTableInstance::GetDefault();
  robotInstance.StartServer("", "127.0.0.1", "", kPort);

  driver::ThunderAutoProject project(projectPath);
  REQUIRE(project.isLoaded());
  const auto createdTime = std::chrono::steady_clock::now();

  std::atomic<int> numUpdates = 0;
  project.registerRemoteUpdateSubscriber([&]() { numUpdates++; });

  auto editorInstance = wpi::nt::NetworkTableInstance::Create();
  editorInstance.StartClient("ThunderLibDriverTests");
  editorInstance.SetServer("127.0.0.1", kPort);

  const auto editorTable = editorInstance.GetTable("ThunderAuto");
  core::ThunderAutoProjectState editorState = core::LoadThunderAutoProject(projectPath)->state();
  editorState.trajectories.begin()->second.setEndAction("NewAction");
  const std::vector<uint8_t> state = core::SerializeThunderAutoProjectStateForTransmission(editorState);

  auto sendUpdate = [&](const std::string& timestamp) {
    editorTable->PutRaw(project.getName(), state);
    editorTable->GetSubTable("Timestamps")->PutString(project.getName(), timestamp);
    editorInstance.Flush();
    std::this_thread::sleep_for(500ms);
  };

  std::this_thread::sleep_until(createdTime + 10500ms);
  REQUIRE(editorInstance.IsConnected());

  DriverStationSim::SetEnabled(true);
  DriverStationSim::SetFmsAttached(false);
  sendUpdate("enabled");
  CHECK(numUpdates == 0);

  DriverStationSim::SetEnabled(false);
  DriverStationSim::SetFmsAttached(true);
  sendUpdate("fms");
  CHECK(numUpdates == 0);

  DriverStationSim::SetEnabled(false);
  DriverStationSim::SetFmsAttached(false);
  sendUpdate("disabled");
  CHECK(numUpdates == 1);

  wpi::nt::NetworkTableInstance::Destroy(editorInstance);
  robotInstance.StopServer();
}

/**
 * The robot must end up with exactly what was sent, starting with the first update.
 */
TEST_CASE("ThunderAutoProjectRemoteUpdateTests.AppliesChanges", "[ThunderAutoProjectRemoteUpdateTests]") {
  using wpi::sim::DriverStationSim;

  constexpr unsigned int kPort = 15111;

  const std::filesystem::path projectPath = kTestResourcesPath / "ThunderAuto" / "Commands.thunderauto";

  HAL_Initialize();
  DriverStationSim::SetDsAttached(true);
  DriverStationSim::SetEnabled(false);
  DriverStationSim::SetFmsAttached(false);

  auto robotInstance = wpi::nt::NetworkTableInstance::GetDefault();
  robotInstance.StartServer("", "127.0.0.1", "", kPort);

  driver::ThunderAutoProject project(projectPath);
  REQUIRE(project.isLoaded());
  const auto createdTime = std::chrono::steady_clock::now();

  struct Update {
    StringSet updatedTrajectories, removedTrajectories, updatedAutoModes, removedAutoModes;
  };
  std::mutex updatesMutex;
  std::vector<Update> updates;
  const auto subscriberId = project.registerRemoteUpdateSubscriber(
      [&](const StringSet& updatedTrajectories, const StringSet& removedTrajectories,
          const StringSet& updatedAutoModes, const StringSet& removedAutoModes) {
        std::lock_guard<std::mutex> lk(updatesMutex);
        updates.push_back({updatedTrajectories, removedTrajectories, updatedAutoModes, removedAutoModes});
      });

  auto editorInstance = wpi::nt::NetworkTableInstance::Create();
  editorInstance.StartClient("ThunderLibDriverTests");
  editorInstance.SetServer("127.0.0.1", kPort);

  const auto editorTable = editorInstance.GetTable("ThunderAuto");
  core::ThunderAutoProjectState state = core::LoadThunderAutoProject(projectPath)->state();

  int numSent = 0;
  auto sendUpdate = [&]() -> std::vector<Update> {
    editorTable->PutRaw(project.getName(), core::SerializeThunderAutoProjectStateForTransmission(state));
    editorTable->GetSubTable("Timestamps")->PutString(project.getName(), std::to_string(numSent++));
    editorInstance.Flush();
    std::this_thread::sleep_for(500ms);

    std::lock_guard<std::mutex> lk(updatesMutex);
    return std::exchange(updates, {});
  };

  std::this_thread::sleep_until(createdTime + 10500ms);
  REQUIRE(editorInstance.IsConnected());

  // The first update must be compared to the project that was loaded.
  const core::ThunderAutoTrajectorySkeleton trajectory = state.trajectories.at("WithStop");
  state.trajectoryDelete("WithStop");
  {
    const std::vector<Update> received = sendUpdate();
    REQUIRE(received.size() == 1);
    CHECK(received[0].removedTrajectories == StringSet{"WithStop"});
    CHECK(received[0].updatedTrajectories.empty());
    CHECK(received[0].updatedAutoModes.empty());
    CHECK(received[0].removedAutoModes.empty());

    CHECK_FALSE(project.hasTrajectory("WithStop"));
    CHECK(std::unique_ptr<driver::ThunderAutoTrajectory>(project.getTrajectory("WithStop")) == nullptr);
    CHECK(project.getTrajectorySkeletons().empty());
  }

  // The robot already has this.
  CHECK(sendUpdate().empty());

  // Swap the steps of an auto mode, and add the trajectory again.
  auto& steps = state.autoModes.at("TwoSteps").steps;
  steps.reverse();
  state.trajectories.emplace("WithStop", trajectory);
  {
    const std::vector<Update> received = sendUpdate();
    REQUIRE(received.size() == 1);
    CHECK(received[0].updatedTrajectories == StringSet{"WithStop"});
    CHECK(received[0].updatedAutoModes == StringSet{"TwoSteps"});

    CHECK(std::unique_ptr<driver::ThunderAutoTrajectory>(project.getTrajectory("WithStop")) != nullptr);

    const std::unique_ptr<driver::ThunderAutoMode> autoMode(project.getAutoMode("TwoSteps"));
    REQUIRE(autoMode != nullptr);
    const std::unique_ptr<driver::ThunderAutoModeStep> firstStep(autoMode->getFirstStep());
    REQUIRE(firstStep != nullptr);
    CHECK(firstStep->getItemName() == "B");
  }

  state.autoModeDelete("TwoSteps");
  {
    const std::vector<Update> received = sendUpdate();
    REQUIRE(received.size() == 1);
    CHECK(received[0].removedAutoModes == StringSet{"TwoSteps"});

    CHECK_FALSE(project.hasAutoMode("TwoSteps"));
    CHECK(std::unique_ptr<driver::ThunderAutoMode>(project.getAutoMode("TwoSteps")) == nullptr);
  }

  // After a subscriber is unregistered, its callback must not be running anymore.
  REQUIRE(project.unregisterRemoteUpdateSubscriber(subscriberId));

  std::promise<void> callbackStarted;
  std::atomic<bool> callbackEnded = false;
  const auto slowSubscriberId = project.registerRemoteUpdateSubscriber([&]() {
    callbackStarted.set_value();
    std::this_thread::sleep_for(300ms);
    callbackEnded = true;
  });

  // Callbacks are allowed to unregister themselves.
  std::atomic<int> numSelfUnregisterCalls = 0;
  driver::ThunderAutoProject::RemoteUpdateSubscriberID selfUnregisterId = 0;
  selfUnregisterId = project.registerRemoteUpdateSubscriber([&]() {
    numSelfUnregisterCalls++;
    project.unregisterRemoteUpdateSubscriber(selfUnregisterId);
  });

  state.trajectoryDelete("WithStop");
  auto sent = std::async(std::launch::async, [&]() { sendUpdate(); });
  REQUIRE(callbackStarted.get_future().wait_for(5s) == std::future_status::ready);
  CHECK(project.unregisterRemoteUpdateSubscriber(slowSubscriberId));
  CHECK(callbackEnded);
  sent.wait();

  CHECK(numSelfUnregisterCalls == 1);
  CHECK_FALSE(project.unregisterRemoteUpdateSubscriber(selfUnregisterId));

  wpi::nt::NetworkTableInstance::Destroy(editorInstance);
  robotInstance.StopServer();
}
