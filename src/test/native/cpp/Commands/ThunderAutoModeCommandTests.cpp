#include "CommandTestFixture.hpp"

#include <ThunderLib/Commands/ThunderAutoModeCommand.hpp>

using namespace thunder;
using Log = std::vector<std::string>;

TEST_CASE_METHOD(CommandTestFixture,
                 "ThunderAutoModeCommandTests.RestartsAfterBeingCancelled",
                 "[ThunderAutoModeCommandTests]") {
  registerLoggedAction("A", false);
  registerLoggedAction("B", true);

  wpi::cmd::CommandPtr command = ThunderAutoModeCommand("TwoSteps", project, properties).ToPtr();

  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  runFor(100_ms);
  command.Cancel();
  CHECK(log == Log{"A start", "A end"});

  log.clear();
  registerLoggedAction("A", true);

  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  runFor(200_ms);
  CHECK(log == Log{"A start", "A end", "B start", "B end"});
  CHECK_FALSE(command.IsScheduled());
}
