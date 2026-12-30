#include <ThunderLibDriverTests/ThunderLibDriverTests.hpp>

#include <ThunderLibDriver/Auto/ThunderAutoProject.hpp>

using namespace thunder;

TEST_CASE("ThunderAutoProjectTests.UnloadedProject", "[ThunderAutoProjectTests]") {
  const driver::ThunderAutoProject project(kTestResourcesPath / "ThunderAuto" / "DoesNotExist.thunderauto");
  REQUIRE_FALSE(project.isLoaded());

  CHECK(project.getName().empty());
  CHECK_FALSE(project.hasAction("A"));
  CHECK_FALSE(project.getAction("A").has_value());
  CHECK_FALSE(project.hasTrajectory("WithStop"));
  CHECK(project.getTrajectory("WithStop") == nullptr);
  CHECK(project.getTrajectoryNames().empty());
  CHECK_FALSE(project.hasAutoMode("TwoSteps"));
  CHECK(project.getAutoMode("TwoSteps") == nullptr);
  CHECK(project.getAutoModeNames().empty());
  CHECK(project.getFieldSymmetry() == driver::FieldSymmetry::NONE);
  CHECK(project.getFieldDimensions().width == 0_m);
  CHECK(project.getFieldDimensions().length == 0_m);
}
