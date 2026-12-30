#include <ThunderLibDriverTests/ThunderLibDriverTests.hpp>

#include <ThunderLibDriver/Auto/ThunderAutoProject.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/simulation/DriverStationSim.hpp>
#include <atomic>
#include <chrono>
#include <string>
#include <thread>

using namespace thunder;
using namespace std::chrono_literals;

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
  const std::vector<uint8_t> state = core::SerializeThunderAutoProjectStateForTransmission(
      core::LoadThunderAutoProject(projectPath)->state());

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
