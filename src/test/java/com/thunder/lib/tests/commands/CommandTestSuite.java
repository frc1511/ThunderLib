package com.thunder.lib.tests.commands;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;

import com.thunder.lib.auto.ThunderAutoProject;
import com.thunder.lib.tests.BaseTestSuite;
import com.thunder.lib.trajectory.HolonomicDriveController;
import com.thunder.lib.trajectory.ThunderTrajectoryRunnerProperties;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Base class for tests that run commands from the Commands project in an
 * enabled, simulated robot with simulated time.
 *
 * The project has:
 * <ul>
 * <li>Actions "A" and "B", and "Group", which runs them in sequence.</li>
 * <li>Trajectory "WithStop": like the one in the SimpleTrajectory project (see
 * ThunderAutoProjectTestSuite), with action "Positioned" at 1.75 seconds, stop
 * action "Stop" at 3.5 seconds, and end action "End".</li>
 * <li>Auto mode "TwoSteps", which runs "A" and then "B".</li>
 * </ul>
 */
abstract class CommandTestSuite extends BaseTestSuite {
  protected ThunderAutoProject m_project;
  protected ThunderTrajectoryRunnerProperties m_properties;

  protected int m_numPoseResets = 0;

  /** Everything that the actions did, in order. */
  protected final List<String> m_log = new ArrayList<>();

  @BeforeEach
  void setUpProject() {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    SimHooks.pauseTiming();

    m_project = new ThunderAutoProject(TEST_RESOURCES_DIR + "/ThunderAuto/Commands.thunderauto");
    m_project.disableRemoteUpdates();
    assertTrue(m_project.isLoaded());

    HolonomicDriveController controller = new HolonomicDriveController(
        new PIDController(0, 0, 0),
        new PIDController(0, 0, 0),
        new ProfiledPIDController(0, 0, 0, new TrapezoidProfile.Constraints(1, 1)));

    m_properties = new ThunderTrajectoryRunnerProperties(
        Pose2d::new,
        pose -> m_numPoseResets++,
        velocities -> {
        },
        controller);
  }

  @AfterEach
  void tearDownProject() {
    CommandScheduler.getInstance().cancelAll();
    SimHooks.resumeTiming();
    DriverStationSim.resetData();
  }

  /** Registers an action that logs when it starts and ends. */
  protected void registerLoggedAction(String name, boolean endsImmediately) {
    m_project.registerActionCommand(name, new FunctionalCommand(
        () -> m_log.add(name + " start"),
        () -> {
        },
        interrupted -> m_log.add(name + " end"),
        () -> endsImmediately));
  }

  protected void runFor(double seconds) {
    for (double elapsed = 0; elapsed < seconds; elapsed += 0.02) {
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
    }
  }
}
