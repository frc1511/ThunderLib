package com.thunder.lib.tests.commands;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import static org.junit.jupiter.api.Assertions.*;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import com.thunder.lib.auto.ThunderAutoProject;
import com.thunder.lib.commands.ThunderAutoTrajectoryCommand;
import com.thunder.lib.tests.BaseTestSuite;
import com.thunder.lib.trajectory.HolonomicDriveController;
import com.thunder.lib.trajectory.ThunderTrajectoryRunnerProperties;
import com.thunder.lib.trajectory.ThunderTrajectoryRunnerProperties.DriveControllerInputData;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

public class ThunderAutoTrajectoryCommandTestSuite extends BaseTestSuite {
  private static final double TRAJ_DOUBLE_TOLERANCE = 1e-2;
  private static final Path ROTATIONAL_PROJECT_PATH = Path.of(TEST_RESOURCES_DIR, "ThunderAuto",
      "SimpleTrajectory.thunderauto");

  private Pose2d m_resetPose;
  private ChassisVelocities m_velocities;
  private DriveControllerInputData m_controllerData;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    SimHooks.resumeTiming();
    DriverStationSim.resetData();
  }

  /**
   * Runs the start of the trajectory in the SimpleTrajectory project (see
   * ThunderAutoProjectTestSuite) to midway through the first straightaway. The
   * robot always reports a rotation of zero, so the resulting robot-relative
   * velocities are also field-relative.
   */
  private void runSimpleTrajectory(Path projectPath, AllianceStationID allianceStation) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAllianceStationId(allianceStation);
    DriverStationSim.notifyNewData();

    ThunderAutoProject project = new ThunderAutoProject(projectPath.toString());
    project.disableRemoteUpdates();
    assertTrue(project.isLoaded());

    HolonomicDriveController controller = new HolonomicDriveController(
        new PIDController(0, 0, 0),
        new PIDController(0, 0, 0),
        new ProfiledPIDController(0, 0, 0, new TrapezoidProfile.Constraints(1, 1)));

    ThunderTrajectoryRunnerProperties properties = new ThunderTrajectoryRunnerProperties(
        Pose2d::new,
        pose -> m_resetPose = pose,
        (velocities, controllerData) -> {
          m_velocities = velocities;
          m_controllerData = controllerData;
        },
        controller);

    ThunderAutoTrajectoryCommand command = new ThunderAutoTrajectoryCommand("MySimpleTrajectory", project,
        properties);
    assertTrue(command.isValid());

    command.initialize();
    CommandScheduler.getInstance().run(); // Finish the start action
    command.execute(); // Start following the trajectory

    SimHooks.stepTiming(1.75);
    command.execute();
  }

  @Test
  void blueAllianceTest() {
    runSimpleTrajectory(ROTATIONAL_PROJECT_PATH, AllianceStationID.BLUE_1);

    // Same as in the project, but in WPILib's coordinate system.
    assertEquals(0.975, m_resetPose.getX(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-2.66, m_resetPose.getY(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-1.0, m_resetPose.getRotation().getCos(), TRAJ_DOUBLE_TOLERANCE);

    assertEquals(3.475, m_controllerData.targetPose.getX(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-2.66, m_controllerData.targetPose.getY(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(1.0, m_controllerData.heading.getCos(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(2.0, m_velocities.vx, TRAJ_DOUBLE_TOLERANCE);
    assertEquals(0.0, m_velocities.vy, TRAJ_DOUBLE_TOLERANCE);
  }

  @Test
  void redAllianceRotationalTest() {
    runSimpleTrajectory(ROTATIONAL_PROJECT_PATH, AllianceStationID.RED_1);

    assertEquals(-0.975, m_resetPose.getX(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(2.66, m_resetPose.getY(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(1.0, m_resetPose.getRotation().getCos(), TRAJ_DOUBLE_TOLERANCE);

    assertEquals(-3.475, m_controllerData.targetPose.getX(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(2.66, m_controllerData.targetPose.getY(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-1.0, m_controllerData.heading.getCos(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-2.0, m_velocities.vx, TRAJ_DOUBLE_TOLERANCE);
    assertEquals(0.0, m_velocities.vy, TRAJ_DOUBLE_TOLERANCE);
  }

  @Test
  void redAllianceReflectionalTest(@TempDir Path tempDir) throws IOException {
    // Same project, but on the 2024 field, which is mirrored.
    String contents = Files.readString(ROTATIONAL_PROJECT_PATH);
    String reflectionalContents = contents.replace("\"img\": \"2025\"", "\"img\": \"2024\"");
    assertNotEquals(contents, reflectionalContents);
    Path projectPath = tempDir.resolve("Reflectional.thunderauto");
    Files.writeString(projectPath, reflectionalContents);

    runSimpleTrajectory(projectPath, AllianceStationID.BLUE_1);
    Pose2d blueResetPose = m_resetPose;
    ChassisVelocities blueVelocities = m_velocities;
    CommandScheduler.getInstance().cancelAll();

    runSimpleTrajectory(projectPath, AllianceStationID.RED_1);

    // Mirrored across the center line, so only X changes.
    assertTrue(Math.abs(blueResetPose.getX()) > 0.1);
    assertEquals(-blueResetPose.getX(), m_resetPose.getX(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(blueResetPose.getY(), m_resetPose.getY(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-1.0, blueResetPose.getRotation().getCos(), TRAJ_DOUBLE_TOLERANCE);
    assertEquals(1.0, m_resetPose.getRotation().getCos(), TRAJ_DOUBLE_TOLERANCE);

    assertEquals(2.0, blueVelocities.vx, TRAJ_DOUBLE_TOLERANCE);
    assertEquals(-2.0, m_velocities.vx, TRAJ_DOUBLE_TOLERANCE);
    assertEquals(0.0, m_velocities.vy, TRAJ_DOUBLE_TOLERANCE);
  }
}
