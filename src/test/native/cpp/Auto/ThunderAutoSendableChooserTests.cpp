#include <ThunderLibTests/ThunderLibTests.hpp>

#include <ThunderLib/Auto/ThunderAutoProject.hpp>
#include <ThunderLib/Auto/ThunderAutoSendableChooser.hpp>
#include <ThunderLibCore/Auto/ThunderAutoProject.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/nt/NetworkTable.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/tunables/MockTunableBackend.hpp>
#include <wpi/tunables/TunableRegistry.hpp>
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <thread>

using namespace thunder;
using namespace std::chrono_literals;

using StringSet = std::set<std::string>;

/**
 * Choosers must follow remote updates, but only change on the main thread, when the scheduler runs.
 *
 * This takes more than 10 seconds because projects ignore remote updates for that long after they are
 * created.
 */
TEST_CASE("ThunderAutoSendableChooserTests.RemoteUpdates", "[ThunderAutoSendableChooserTests]") {
  using wpi::sim::DriverStationSim;
  using enum ThunderAutoSendableChooserSelectionType;

  constexpr unsigned int kPort = 15112;

  const std::filesystem::path projectPath = kTestResourcesPath / "ThunderAuto" / "Commands.thunderauto";

  HAL_Initialize();
  DriverStationSim::SetDsAttached(true);
  DriverStationSim::SetEnabled(false);
  DriverStationSim::SetFmsAttached(false);
  DriverStationSim::NotifyNewData();

  auto backend = std::make_shared<wpi::tunables::MockTunableBackend>();
  wpi::tunables::TunableRegistry::Reset();
  wpi::tunables::TunableRegistry::RegisterBackend("", backend);

  auto robotInstance = wpi::nt::NetworkTableInstance::GetDefault();
  robotInstance.StartServer("", "127.0.0.1", "", kPort);

  auto project = std::make_shared<ThunderAutoProject>(projectPath);
  REQUIRE(project->isLoaded());
  const auto createdTime = std::chrono::steady_clock::now();

  auto someChooser = std::make_unique<ThunderAutoSendableChooser>("Some");
  someChooser->includeProjectSource(project);
  CHECK(someChooser->addAutoModeFromProject("Commands", "TwoSteps"));
  CHECK(someChooser->addCustomCommand("Custom", wpi::cmd::None()));

  ThunderAutoSendableChooser allChooser("All");
  allChooser.includeProjectSource(project, true, true);

  auto runRobotLoop = []() {
    wpi::cmd::CommandScheduler::GetInstance().Run();
    wpi::tunables::TunableRegistry::Update();
  };
  auto getOptions = [&](const std::string& key) {
    const std::vector<std::string> options = backend->GetStringVector("/" + key + "/options");
    const StringSet optionsSet(options.begin(), options.end());
    CHECK(optionsSet.size() == options.size());
    return optionsSet;
  };

  runRobotLoop();
  CHECK(getOptions("Some") == StringSet{"Do Nothing", "Custom", "TwoSteps"});
  CHECK(getOptions("All") == StringSet{"Do Nothing", "TwoSteps", "WithStop"});

  auto editorInstance = wpi::nt::NetworkTableInstance::Create();
  editorInstance.StartClient("ThunderLibTests");
  editorInstance.SetServer("127.0.0.1", kPort);

  const auto editorTable = editorInstance.GetTable("ThunderAuto");
  core::ThunderAutoProjectState state = core::LoadThunderAutoProject(projectPath)->state();

  int numSent = 0;
  auto sendUpdate = [&]() {
    editorTable->PutRaw("Commands", core::SerializeThunderAutoProjectStateForTransmission(state));
    editorTable->GetSubTable("Timestamps")->PutString("Commands", std::to_string(numSent++));
    editorInstance.Flush();
    std::this_thread::sleep_for(500ms);
  };

  std::this_thread::sleep_until(createdTime + 10500ms);
  REQUIRE(editorInstance.IsConnected());

  // Change and add things.
  const core::ThunderAutoMode twoSteps = state.autoModes.at("TwoSteps");
  state.trajectories.emplace("NewTrajectory", state.trajectories.at("WithStop"));
  state.trajectories.at("WithStop").setEndAction("A");
  state.autoModes.emplace("NewMode", twoSteps);
  sendUpdate();

  wpi::tunables::TunableRegistry::Update();
  CHECK(getOptions("All") == StringSet{"Do Nothing", "TwoSteps", "WithStop"});

  runRobotLoop();
  CHECK(getOptions("Some") == StringSet{"Do Nothing", "Custom", "TwoSteps"});
  CHECK(getOptions("All") == StringSet{"Do Nothing", "TwoSteps", "WithStop", "NewTrajectory", "NewMode"});

  backend->SetString("/Some/selected", "TwoSteps");
  runRobotLoop();
  CHECK(someChooser->getSelected().type == AUTO_MODE);
  CHECK(someChooser->getSelected().itemName == "TwoSteps");

  // Remove things. The selection must not be used anymore, even if the scheduler didn't run yet.
  state.autoModeDelete("TwoSteps");
  state.trajectoryDelete("WithStop");
  sendUpdate();

  CHECK(someChooser->getSelected().type == NONE);

  runRobotLoop();
  CHECK(getOptions("Some") == StringSet{"Do Nothing", "Custom"});
  CHECK(getOptions("All") == StringSet{"Do Nothing", "NewTrajectory", "NewMode"});

  // Replace an auto mode with a trajectory that has the same name, and undo deleting the other auto mode.
  state.autoModeDelete("NewMode");
  state.trajectories.emplace("NewMode", state.trajectories.at("NewTrajectory"));
  state.autoModes.emplace("TwoSteps", twoSteps);
  sendUpdate();

  runRobotLoop();
  CHECK(getOptions("Some") == StringSet{"Do Nothing", "Custom", "TwoSteps"});
  CHECK(getOptions("All") == StringSet{"Do Nothing", "NewTrajectory", "NewMode", "TwoSteps"});
  CHECK(someChooser->getSelected().itemName == "TwoSteps");

  backend->SetString("/All/selected", "NewMode");
  runRobotLoop();
  CHECK(allChooser.getSelected().type == TRAJECTORY);

  // A chooser that was destroyed must not receive any more updates.
  someChooser.reset();
  state.trajectoryDelete("NewTrajectory");
  sendUpdate();

  runRobotLoop();
  CHECK(getOptions("All") == StringSet{"Do Nothing", "NewMode", "TwoSteps"});

  wpi::nt::NetworkTableInstance::Destroy(editorInstance);
  robotInstance.StopServer();
  wpi::tunables::TunableRegistry::Reset();
}
