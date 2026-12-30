#include <ThunderLibCoreTests/ThunderLibCoreTests.hpp>

#include <ThunderLibCore/Auto/ThunderAutoMode.hpp>
#include <ThunderLibCore/Auto/ThunderAutoProject.hpp>

using namespace thunder::core;

TEST_CASE("ThunderAutoModeTests.VerifyContinuityGoodAutoMode", "[ThunderAutoModeTests]") {
  /*

  |- Action
  |- Boolean Branch
  |  |- True:
  |  |  |- (1,2,90_deg -> 1,3,135_deg) (Trajectory1)
  |  |  |- (1,3,135_deg -> 3,4,180_deg) (Trajectory2)
  |  |- False:
  |  |  |- (2,3,180_deg -> 3,4,180_deg) (Trajectory3)
  |- (3,4,180_deg -> 5,7,90_deg) (Trajectory4)
  |- Switch Branch
  |  |- Case 0:
  |  |  |- (5,7,90_deg -> 9,10,180_deg) (Trajectory5)
  |  |- Case 1:
  |  |  |- (5,7,90_deg -> 6,8,135_deg) (Trajectory6)
  |  |  |- (6,8,135_deg -> 9,10,180_deg) (Trajectory7)
  |  |- Default:
  |  |  |- (5,7,90_deg -> 9,10,180_deg) (Trajectory8)
  |- Boolean Branch
  |  |- True:
  |  |  |- (9,10,180_deg -> 9,11,180_deg) (Trajectory9)
  |  |  |- (9,11,180_deg -> 9,10,180_deg) (Trajectory10)
  |  |- False:

  */

  std::map<std::string, ThunderAutoTrajectorySkeleton> trajectories;
  trajectories["Trajectory1"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(1_m, 2_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(1_m, 3_m), 0_deg, {}},
      },
      90_deg, 135_deg);

  trajectories["Trajectory2"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(1_m, 3_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(3_m, 4_m), 0_deg, {}},
      },
      135_deg, 180_deg);

  trajectories["Trajectory3"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(2_m, 3_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(3_m, 4_m), 0_deg, {}},
      },
      180_deg, 180_deg);

  trajectories["Trajectory4"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(3_m, 4_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
      },
      180_deg, 90_deg);

  trajectories["Trajectory5"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      90_deg, 180_deg);

  trajectories["Trajectory6"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(6_m, 8_m), 0_deg, {}},
      },
      90_deg, 135_deg);

  trajectories["Trajectory7"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(6_m, 8_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      135_deg, 180_deg);

  trajectories["Trajectory8"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      90_deg, 180_deg);

  trajectories["Trajectory9"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 11_m), 0_deg, {}},
      },
      180_deg, 180_deg);

  trajectories["Trajectory10"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 11_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      180_deg, 180_deg);

  ThunderAutoMode autoMode;
  {
    // Action step
    auto step1 = std::make_unique<ThunderAutoModeActionStep>();
    step1->actionName = "Action1";

    // Bool Branch step
    auto step2TrueStep1 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step2TrueStep1->trajectoryName = "Trajectory1";
    auto step2TrueStep2 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step2TrueStep2->trajectoryName = "Trajectory2";
    auto step2Else = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step2Else->trajectoryName = "Trajectory3";

    auto step2 = std::make_unique<ThunderAutoModeBoolBranchStep>();
    step2->conditionName = "booleanCondition1";
    step2->trueBranch.push_back(std::move(step2TrueStep1));
    step2->trueBranch.push_back(std::move(step2TrueStep2));
    step2->elseBranch.push_back(std::move(step2Else));

    // Trajectory Step
    auto step3 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step3->trajectoryName = "Trajectory4";

    // Switch Branch step
    auto step4Case0 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step4Case0->trajectoryName = "Trajectory5";
    auto step4Case1Step1 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step4Case1Step1->trajectoryName = "Trajectory6";
    auto step4Case1Step2 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step4Case1Step2->trajectoryName = "Trajectory7";
    auto step4Default = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step4Default->trajectoryName = "Trajectory8";

    auto step4 = std::make_unique<ThunderAutoModeSwitchBranchStep>();
    step4->conditionName = "switchCondition1";
    step4->caseBranches[0].push_back(std::move(step4Case0));
    step4->caseBranches[1].push_back(std::move(step4Case1Step1));
    step4->caseBranches[1].push_back(std::move(step4Case1Step2));
    step4->defaultBranch.push_back(std::move(step4Default));

    auto step5TrueStep1 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step5TrueStep1->trajectoryName = "Trajectory9";
    auto step5TrueStep2 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step5TrueStep2->trajectoryName = "Trajectory10";

    auto step5 = std::make_unique<ThunderAutoModeBoolBranchStep>();
    step5->conditionName = "booleanCondition2";
    step5->trueBranch.push_back(std::move(step5TrueStep1));
    step5->trueBranch.push_back(std::move(step5TrueStep2));

    autoMode.steps.push_back(std::move(step1));
    autoMode.steps.push_back(std::move(step2));
    autoMode.steps.push_back(std::move(step3));
    autoMode.steps.push_back(std::move(step4));
    autoMode.steps.push_back(std::move(step5));
  }

  ThunderAutoModeStepTrajectoryBehavior behavior = autoMode.getTrajectoryBehavior(trajectories);
  REQUIRE(behavior.runsTrajectory);
  REQUIRE_FALSE(behavior.errorInfo);
  CHECK(behavior.startPose == std::nullopt);
  CHECK(behavior.endPose == wpi::math::Pose2d(9_m, 10_m, 180_deg));
  REQUIRE(behavior.trajectoryStepRange.has_value());
  CHECK(behavior.trajectoryStepRange->first == 1UL);
  CHECK(behavior.trajectoryStepRange->second == 4UL);
}

TEST_CASE("ThunderAutoModeTests.VerifyContinuityBadAutoMode", "[ThunderAutoModeTests]") {
  /*

  |- Switch Branch
  |  |- Case 0:
  |  |  |- (5,7,90_deg -> 9,10,180_deg) (Trajectory1)
  |  |- Case 1:
  |  |  |- (5,7,90_deg -> 6,8,135_deg) (Trajectory2)
  |  |  |- (7,8,135_deg -> 9,10,180_deg) (Trajectory3)
  |  |- Default:
  |  |  |- (5,7,90_deg -> 9,10,180_deg) (Trajectory4)

  */

  std::map<std::string, ThunderAutoTrajectorySkeleton> trajectories;
  trajectories["Trajectory1"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      90_deg, 180_deg);

  trajectories["Trajectory2"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(6_m, 8_m), 0_deg, {}},
      },
      90_deg, 135_deg);

  trajectories["Trajectory3"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(7_m, 8_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      135_deg, 180_deg);

  trajectories["Trajectory4"] = ThunderAutoTrajectorySkeleton(
      {
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(5_m, 7_m), 0_deg, {}},
          ThunderAutoTrajectorySkeletonWaypoint{Point2d(9_m, 10_m), 0_deg, {}},
      },
      90_deg, 180_deg);

  ThunderAutoMode autoMode;
  {
    // Switch Branch step
    auto step1Case0 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step1Case0->trajectoryName = "Trajectory1";
    auto step1Case1Step1 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step1Case1Step1->trajectoryName = "Trajectory2";
    auto step1Case1Step2 = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step1Case1Step2->trajectoryName = "Trajectory3";
    auto step1Default = std::make_unique<ThunderAutoModeTrajectoryStep>();
    step1Default->trajectoryName = "Trajectory4";

    auto step1 = std::make_unique<ThunderAutoModeSwitchBranchStep>();
    step1->conditionName = "switchCondition1";
    step1->caseBranches[0].push_back(std::move(step1Case0));
    step1->caseBranches[1].push_back(std::move(step1Case1Step1));
    step1->caseBranches[1].push_back(std::move(step1Case1Step2));
    step1->defaultBranch.push_back(std::move(step1Default));

    autoMode.steps.push_back(std::move(step1));
  }

  ThunderAutoModeStepTrajectoryBehavior behavior = autoMode.getTrajectoryBehavior(trajectories);
  REQUIRE(behavior.runsTrajectory);
  REQUIRE_FALSE(behavior.errorInfo.isTrajectoryMissing);
  REQUIRE(behavior.errorInfo.containsNonContinuousSequence);
  CHECK(behavior.startPose == std::nullopt);
  CHECK(behavior.endPose == std::nullopt);
  REQUIRE(behavior.trajectoryStepRange.has_value());
  CHECK(behavior.trajectoryStepRange->first == 0UL);
  CHECK(behavior.trajectoryStepRange->second == 0UL);
}

static void VerifyThunderAutoModeStepPath(const ThunderAutoModeStepPath& actual,
                                          const ThunderAutoModeStepPath& expected) {
  std::span<const ThunderAutoModeStepDirectoryPath::Node> actualDirectoryPath = actual.directoryPath().path();
  std::span<const ThunderAutoModeStepDirectoryPath::Node> expectedDirectoryPath =
      expected.directoryPath().path();

  REQUIRE(actualDirectoryPath.size() == expectedDirectoryPath.size());

  for (size_t i = 0; i < actualDirectoryPath.size(); i++) {
    CHECK(actualDirectoryPath[i] == expectedDirectoryPath[i]);
  }

  CHECK(actual.stepIndex() == expected.stepIndex());
}

// Trajectories are named after where they start and end, in meters.
static std::map<std::string, ThunderAutoTrajectorySkeleton> MakeSwitchBranchTrajectories() {
  std::map<std::string, ThunderAutoTrajectorySkeleton> trajectories;
  for (const auto& [name, start, end] : {std::tuple{"1-2", 1_m, 2_m}, {"1-3", 1_m, 3_m}, {"2-4", 2_m, 4_m}}) {
    trajectories[name] = ThunderAutoTrajectorySkeleton(
        {
            ThunderAutoTrajectorySkeletonWaypoint{Point2d(start, 1_m), 0_deg, {}},
            ThunderAutoTrajectorySkeletonWaypoint{Point2d(end, 1_m), 0_deg, {}},
        },
        0_deg, 0_deg);
  }
  return trajectories;
}

static std::unique_ptr<ThunderAutoModeTrajectoryStep> MakeTrajectoryStep(const std::string& trajectoryName) {
  auto step = std::make_unique<ThunderAutoModeTrajectoryStep>();
  step->trajectoryName = trajectoryName;
  return step;
}

TEST_CASE("ThunderAutoModeTests.SwitchBranchWithMultipleEndPoses", "[ThunderAutoModeTests]") {
  const auto trajectories = MakeSwitchBranchTrajectories();

  // One branch of the switch ends at either 2 m or 3 m, and the other one always ends at 2 m.
  auto multipleEndPosesStep = std::make_unique<ThunderAutoModeBoolBranchStep>();
  multipleEndPosesStep->trueBranch.push_back(MakeTrajectoryStep("1-2"));
  multipleEndPosesStep->elseBranch.push_back(MakeTrajectoryStep("1-3"));

  auto switchStep = std::make_unique<ThunderAutoModeSwitchBranchStep>();
  SECTION("In the default branch") {
    switchStep->defaultBranch.push_back(std::move(multipleEndPosesStep));
    switchStep->caseBranches[1].push_back(MakeTrajectoryStep("1-2"));
  }
  SECTION("In a case") {
    switchStep->caseBranches[1].push_back(std::move(multipleEndPosesStep));
    switchStep->defaultBranch.push_back(MakeTrajectoryStep("1-2"));
  }
  SECTION("In a case, with an empty default branch") {
    switchStep->caseBranches[1].push_back(std::move(multipleEndPosesStep));
    switchStep->caseBranches[2].push_back(MakeTrajectoryStep("1-2"));
  }

  ThunderAutoMode autoMode;
  autoMode.steps.push_back(std::move(switchStep));

  ThunderAutoModeStepTrajectoryBehavior behavior = autoMode.getTrajectoryBehavior(trajectories);
  CHECK_FALSE(behavior.errorInfo);
  CHECK_FALSE(behavior.endPose.has_value());

  autoMode.steps.push_back(MakeTrajectoryStep("2-4"));

  behavior = autoMode.getTrajectoryBehavior(trajectories);
  CHECK(behavior.errorInfo.containsNonContinuousSequence);
}

TEST_CASE("ThunderAutoModeTests.SwitchBranchWithEmptyDefault", "[ThunderAutoModeTests]") {
  const auto trajectories = MakeSwitchBranchTrajectories();

  auto switchStep = std::make_unique<ThunderAutoModeSwitchBranchStep>();
  switchStep->caseBranches[1].push_back(MakeTrajectoryStep("1-2"));

  ThunderAutoMode autoMode;
  autoMode.steps.push_back(std::move(switchStep));
  autoMode.steps.push_back(MakeTrajectoryStep("2-4"));

  const ThunderAutoModeStepTrajectoryBehaviorTreeNode tree = autoMode.getTrajectoryBehaviorTree(trajectories);
  CHECK_FALSE(tree.behavior.errorInfo);

  // The robot is assumed to already be where the case ends.
  const ThunderAutoModeStepTrajectoryBehaviorTreeNode& switchNode = tree.childrenVec.at(0);
  const auto casePose = switchNode.childrenMap.at(1).behavior.endPose;
  REQUIRE(casePose.has_value());
  CHECK(switchNode.behavior.endPose == casePose);
  CHECK(switchNode.childrenVec.at(0).behavior.endPose == casePose);
}

TEST_CASE("ThunderAutoModeTests.CommonPathDepth", "[ThunderAutoModeTests]") {
  {
    const ThunderAutoModeStepPath path = ThunderAutoModeStepPath(2);

    CHECK(path.getCommonPathDepth(ThunderAutoModeStepDirectoryPath()) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(1)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2)) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(3)) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(2).step(1)) == 1UL);
  }

  {
    const ThunderAutoModeStepDirectoryPath path = ThunderAutoModeStepPath(2).boolBranch(true);

    CHECK(path.getCommonPathDepth(ThunderAutoModeStepDirectoryPath()) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(1)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2)) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(3)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(2).step(1)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true)) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true).step(3)) == 1UL);
  }

  {
    const ThunderAutoModeStepPath path = ThunderAutoModeStepPath(2).boolBranch(true).step(3);

    CHECK(path.getCommonPathDepth(ThunderAutoModeStepDirectoryPath()) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(1)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2)) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(3)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(2).step(1)) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true)) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true).step(3)) == 2UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true).step(3).boolBranch(false)) ==
          2UL);
  }

  // matchEndStepsWithDirNodes = false

  {
    const ThunderAutoModeStepPath path = ThunderAutoModeStepPath(2);

    CHECK(path.getCommonPathDepth(ThunderAutoModeStepDirectoryPath(), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(1), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2), false) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(3), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(2).step(1), false) == 0UL);
  }

  {
    const ThunderAutoModeStepDirectoryPath path = ThunderAutoModeStepPath(2).boolBranch(true);

    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(1), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(2).step(1), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true).step(3), false) == 1UL);
  }

  {
    const ThunderAutoModeStepPath path = ThunderAutoModeStepPath(2).boolBranch(true).step(3);

    CHECK(path.getCommonPathDepth(ThunderAutoModeStepDirectoryPath(), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(1), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(3), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).switchBranchCase(2).step(1), false) == 0UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true), false) == 1UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true).step(3), false) == 2UL);
    CHECK(path.getCommonPathDepth(ThunderAutoModeStepPath(2).boolBranch(true).step(3).boolBranch(false),
                                  false) == 1UL);
  }
}

TEST_CASE("ThunderAutoModeTests.PathHasParentPath", "[ThunderAutoModeTests]") {
  {
    ThunderAutoModeStepPath path = ThunderAutoModeStepPath(2).switchBranchCase(3).step(1);

    CHECK(path.hasParentPath(ThunderAutoModeStepDirectoryPath()));
    CHECK(path.hasParentPath(ThunderAutoModeStepPath(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(1)));
    CHECK(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1).boolBranch(true)));
  }

  {
    ThunderAutoModeStepPath path = ThunderAutoModeStepPath(2);

    CHECK(path.hasParentPath(ThunderAutoModeStepDirectoryPath()));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(1)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1).boolBranch(true)));
  }
}

TEST_CASE("ThunderAutoModeTests.DirectoryPathHasParentPath", "[ThunderAutoModeTests]") {
  {
    ThunderAutoModeStepDirectoryPath path =
        ThunderAutoModeStepPath(2).switchBranchCase(3).step(1).boolBranch(false);

    CHECK(path.hasParentPath(ThunderAutoModeStepDirectoryPath()));
    CHECK(path.hasParentPath(ThunderAutoModeStepPath(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(1)));
    CHECK(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(2)));
    CHECK(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1).boolBranch(false)));
    CHECK_FALSE(
        path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1).boolBranch(false).step(2)));
  }

  {
    ThunderAutoModeStepDirectoryPath path = ThunderAutoModeStepDirectoryPath();

    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepDirectoryPath()));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(1)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(2)));
    CHECK_FALSE(path.hasParentPath(ThunderAutoModeStepPath(2).switchBranchCase(3).step(1)));
  }
}

TEST_CASE("ThunderAutoModeTests.UpdateStepPathWithRemovalOfStep", "[ThunderAutoModeTests]") {
  const ThunderAutoModeStepPath kStartPath = ThunderAutoModeStepPath(2).switchBranchCase(3).step(1);

  {
    ThunderAutoModeStepPath path = kStartPath;
    ThunderAutoModeStepPath pathToRemove = ThunderAutoModeStepPath(1);
    path.updateWithRemovalOfStep(pathToRemove);

    VerifyThunderAutoModeStepPath(path, ThunderAutoModeStepPath(1).switchBranchCase(3).step(1));
  }

  {
    ThunderAutoModeStepPath path = kStartPath;
    ThunderAutoModeStepPath pathToRemove = ThunderAutoModeStepPath(2).switchBranchCase(3).step(0);
    path.updateWithRemovalOfStep(pathToRemove);

    VerifyThunderAutoModeStepPath(path, ThunderAutoModeStepPath(2).switchBranchCase(3).step(0));
  }

  {
    ThunderAutoModeStepPath path = kStartPath;
    ThunderAutoModeStepPath pathToRemove = ThunderAutoModeStepPath(3);
    path.updateWithRemovalOfStep(pathToRemove);

    VerifyThunderAutoModeStepPath(path, kStartPath);
  }

  {
    ThunderAutoModeStepPath path = kStartPath;
    ThunderAutoModeStepPath pathToRemove = ThunderAutoModeStepPath(2).switchBranchCase(3).step(2);
    path.updateWithRemovalOfStep(pathToRemove);

    VerifyThunderAutoModeStepPath(path, kStartPath);
  }
}

static ThunderAutoMode CreateSimpleAutoMode() {
  /*

  |- (0) Trajectory1
  |- (1) Action1
  |- (2) Trajectory2
  |- (3) BooleanCondition1
  |      |- True:
  |      |  |- (0) Action2
  |      |- Else:
  |      |  |- (0) Action3
  |- (4) SwitchCondition1
  |      |- Case 1:
  |      |  |- (0) Action1
  |      |- Case 2:
  |      |  |- (0) Action2
  |      |- Default:
  |      |  |- (0) Action3

  */

  // Trajectory step
  auto step1 = std::make_unique<ThunderAutoModeTrajectoryStep>();
  step1->trajectoryName = "Trajectory1";

  // Action step
  auto step2 = std::make_unique<ThunderAutoModeActionStep>();
  step2->actionName = "Action1";

  // Trajectory step
  auto step3 = std::make_unique<ThunderAutoModeTrajectoryStep>();
  step3->trajectoryName = "Trajectory2";

  auto step4True = std::make_unique<ThunderAutoModeActionStep>();
  step4True->actionName = "Action2";
  auto step4Else = std::make_unique<ThunderAutoModeActionStep>();
  step4Else->actionName = "Action3";

  auto step4 = std::make_unique<ThunderAutoModeBoolBranchStep>();
  step4->conditionName = "BooleanCondition1";
  step4->trueBranch.push_back(std::move(step4True));
  step4->elseBranch.push_back(std::move(step4Else));

  auto step5 = std::make_unique<ThunderAutoModeSwitchBranchStep>();

  auto step5Case1 = std::make_unique<ThunderAutoModeActionStep>();
  step5Case1->actionName = "Action1";
  auto step5Case2 = std::make_unique<ThunderAutoModeActionStep>();
  step5Case2->actionName = "Action2";
  auto step5Default = std::make_unique<ThunderAutoModeActionStep>();
  step5Default->actionName = "Action3";

  step5->conditionName = "SwitchCondition1";
  step5->caseBranches[1].push_back(std::move(step5Case1));
  step5->caseBranches[2].push_back(std::move(step5Case2));
  step5->defaultBranch.push_back(std::move(step5Default));

  ThunderAutoMode autoMode;
  autoMode.steps.push_back(std::move(step1));
  autoMode.steps.push_back(std::move(step2));
  autoMode.steps.push_back(std::move(step3));
  autoMode.steps.push_back(std::move(step4));
  autoMode.steps.push_back(std::move(step5));

  return autoMode;
}

TEST_CASE("ThunderAutoModeTests.MoveSteps", "[ThunderAutoModeTests]") {
  const ThunderAutoMode kStartAutoMode = CreateSimpleAutoMode();
  const std::string kAutoModeName = "AutoMode";

  ThunderAutoProjectState state;
  state.autoModes[kAutoModeName] = kStartAutoMode;

  state.editorState.view = ThunderAutoEditorState::View::AUTO_MODE;
  ThunderAutoModeEditorState& editorState = state.editorState.autoModeEditorState;
  editorState.currentAutoModeName = kAutoModeName;
  editorState.selectedStepPath = std::nullopt;

  bool res = false;
  ThunderAutoMode expectedAutoMode = kStartAutoMode;

  // Verify do nothing operations

  {
    // Move to same position (does nothing)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepAfterOther(ThunderAutoModeStepPath(1),
                                                                  ThunderAutoModeStepPath(1)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move to same position (does nothing)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepAfterOther(ThunderAutoModeStepPath(1),
                                                                  ThunderAutoModeStepPath(0)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move step under itself (not allowed)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepAfterOther(
                        ThunderAutoModeStepPath(3), ThunderAutoModeStepPath(3).boolBranch(true).step(0)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move to same position (does nothing)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepBeforeOther(ThunderAutoModeStepPath(0),
                                                                   ThunderAutoModeStepPath(0)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move to same position (does nothing)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepBeforeOther(ThunderAutoModeStepPath(0),
                                                                   ThunderAutoModeStepPath(1)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move step under itself (not allowed)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepBeforeOther(
                        ThunderAutoModeStepPath(3), ThunderAutoModeStepPath(3).boolBranch(true).step(0)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move step into current directory (does nothing)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepIntoDirectory(ThunderAutoModeStepPath(0),
                                                                     ThunderAutoModeStepDirectoryPath()));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move step into current directory (does nothing)
    REQUIRE_NOTHROW(
        res = state.currentAutoModeMoveStepIntoDirectory(ThunderAutoModeStepPath(3).boolBranch(true).step(0),
                                                         ThunderAutoModeStepPath(3).boolBranch(true)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  {
    // Move step under itself (not allowed)
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepIntoDirectory(
                        ThunderAutoModeStepPath(3), ThunderAutoModeStepPath(3).boolBranch(true)));
    CHECK_FALSE(res);
    REQUIRE(state.autoModes[kAutoModeName] == kStartAutoMode);
  }

  // Test simple move operations

  {
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepAfterOther(ThunderAutoModeStepPath(0),
                                                                  ThunderAutoModeStepPath(1)));
    REQUIRE(res);

    // The moved step gets selected.
    CHECK(editorState.selectedStepPath == ThunderAutoModeStepPath(1));

    // Verify the auto mode.
    auto step0It = expectedAutoMode.steps.begin();
    auto step1It = std::next(step0It);
    std::swap(*step0It, *step1It);

    REQUIRE(state.autoModes[kAutoModeName] == expectedAutoMode);
  }

  {
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepBeforeOther(ThunderAutoModeStepPath(2),
                                                                   ThunderAutoModeStepPath(1)));
    REQUIRE(res);

    // The moved step gets selected.
    CHECK(editorState.selectedStepPath == ThunderAutoModeStepPath(1));

    // Verify the auto mode.
    auto step1It = std::next(expectedAutoMode.steps.begin());
    auto step2It = std::next(step1It);
    std::swap(*step1It, *step2It);

    REQUIRE(state.autoModes[kAutoModeName] == expectedAutoMode);
  }

  {
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepBeforeOther(ThunderAutoModeStepPath(2),
                                                                   ThunderAutoModeStepPath(4)));
    REQUIRE(res);

    // The moved step gets selected.
    CHECK(editorState.selectedStepPath == ThunderAutoModeStepPath(3));

    // Verify the auto mode.
    auto step2It = std::next(expectedAutoMode.steps.begin(), 2);
    auto step3It = std::next(step2It);
    std::swap(*step2It, *step3It);

    REQUIRE(state.autoModes[kAutoModeName] == expectedAutoMode);
  }

  {
    REQUIRE_NOTHROW(
        res = state.currentAutoModeMoveStepIntoDirectory(ThunderAutoModeStepPath(2).boolBranch(true).step(0),
                                                         ThunderAutoModeStepPath(2).boolBranch(false)));
    REQUIRE(res);

    // The moved step gets selected.
    CHECK(editorState.selectedStepPath == ThunderAutoModeStepPath(2).boolBranch(false).step(1));

    // Verify the auto mode.
    auto step2It = std::next(expectedAutoMode.steps.begin(), 2);
    ThunderAutoModeBoolBranchStep* step2 = static_cast<ThunderAutoModeBoolBranchStep*>(step2It->get());
    step2->elseBranch.push_back(std::move(step2->trueBranch.back()));
    step2->trueBranch.pop_back();

    REQUIRE(state.autoModes[kAutoModeName] == expectedAutoMode);
  }

  {
    // Move into empty directory
    REQUIRE_NOTHROW(res = state.currentAutoModeMoveStepIntoDirectory(
                        ThunderAutoModeStepPath(0), ThunderAutoModeStepPath(2).boolBranch(true)));
    REQUIRE(res);

    // The moved step gets selected.
    CHECK(editorState.selectedStepPath == ThunderAutoModeStepPath(1).boolBranch(true).step(0));

    // Verify the auto mode.
    auto step0It = expectedAutoMode.steps.begin();
    auto step2It = std::next(step0It, 2);
    ThunderAutoModeBoolBranchStep* step2 = static_cast<ThunderAutoModeBoolBranchStep*>(step2It->get());
    step2->trueBranch.push_back(std::move(*step0It));
    expectedAutoMode.steps.erase(step0It);

    REQUIRE(state.autoModes[kAutoModeName] == expectedAutoMode);
  }
}
