package com.thunder.lib.tests.commands;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;
import java.util.Set;

import com.thunder.lib.commands.ThunderAutoTrajectoryCommand;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;

/**
 * Tests for how actions behave when they are run as part of trajectories and
 * action groups.
 */
public class ThunderAutoActionsTestSuite extends CommandTestSuite {
  private void runAction(String name) {
    Command command = m_project.getActionCommand(name);
    CommandScheduler.getInstance().schedule(command);
    runFor(0.1);
    assertFalse(command.isScheduled());
  }

  @Test
  void actionsAndGroupsCanBeReusedTest() {
    registerLoggedAction("A", true);
    registerLoggedAction("B", true);

    runAction("Group");
    runAction("Group");
    runAction("A");

    assertEquals(List.of(
        "A start", "A end", "B start", "B end",
        "A start", "A end", "B start", "B end",
        "A start", "A end"), m_log);
  }

  @Test
  void groupKeepsActionPropertiesTest() {
    var subsystem = new SubsystemBase() {
    };
    m_project.registerActionCommand("A", Commands.runOnce(() -> m_log.add("A"), subsystem).ignoringDisable(true));
    m_project.registerActionCommand("B", Commands.runOnce(() -> m_log.add("B")).ignoringDisable(true));

    Command group = m_project.getActionCommand("Group");
    assertEquals(Set.of(subsystem), group.getRequirements());
    assertTrue(group.runsWhenDisabled());

    m_project.registerActionCommand("B", Commands.runOnce(() -> m_log.add("B")));
    assertFalse(m_project.getActionCommand("Group").runsWhenDisabled());
  }

  @Test
  void unknownTrajectoryDoesNothingTest() {
    var command = new ThunderAutoTrajectoryCommand("DoesNotExist", m_project, m_properties);
    assertFalse(command.isValid());

    CommandScheduler.getInstance().schedule(command);
    runFor(0.1);

    assertEquals(0, m_numPoseResets);
    assertFalse(command.isScheduled());
  }

  @Test
  void cancelWhileDrivingEndsRunningActionsTest() {
    registerLoggedAction("Positioned", false);

    var command = new ThunderAutoTrajectoryCommand("WithStop", m_project, m_properties);
    CommandScheduler.getInstance().schedule(command);
    runFor(2.5);
    assertEquals(List.of("Positioned start"), m_log);

    command.cancel();
    assertEquals(List.of("Positioned start", "Positioned end"), m_log);
  }

  @Test
  void cancelWhileStoppedEndsRunningActionsTest() {
    registerLoggedAction("Positioned", false);
    registerLoggedAction("Stop", false);

    var command = new ThunderAutoTrajectoryCommand("WithStop", m_project, m_properties);
    CommandScheduler.getInstance().schedule(command);
    runFor(4.5);
    assertEquals(List.of("Positioned start", "Stop start"), m_log);

    command.cancel();
    assertEquals(List.of("Positioned start", "Stop start", "Stop end", "Positioned end"), m_log);
  }

  @Test
  void cancelDuringEndActionEndsRunningActionsTest() {
    registerLoggedAction("Positioned", false);
    registerLoggedAction("End", false);

    var command = new ThunderAutoTrajectoryCommand("WithStop", m_project, m_properties);
    CommandScheduler.getInstance().schedule(command);
    runFor(7);
    assertEquals(List.of("Positioned start", "End start"), m_log);

    command.cancel();
    assertEquals(List.of("Positioned start", "End start", "End end", "Positioned end"), m_log);
  }

  @Test
  void actionsCanOutlastTrajectoryTest() {
    // Actions are only ended early if the trajectory is cancelled, not when it
    // finishes normally.
    registerLoggedAction("Positioned", false);

    var command = new ThunderAutoTrajectoryCommand("WithStop", m_project, m_properties);
    CommandScheduler.getInstance().schedule(command);
    runFor(7);

    assertFalse(command.isScheduled());
    assertEquals(List.of("Positioned start"), m_log);
  }

  @Test
  void restartsAfterBeingCancelledWhileStoppedTest() {
    registerLoggedAction("Positioned", true);
    registerLoggedAction("Stop", false);

    var command = new ThunderAutoTrajectoryCommand("WithStop", m_project, m_properties);
    CommandScheduler.getInstance().schedule(command);
    runFor(4);
    command.cancel();

    List<String> expectedLog = List.of("Positioned start", "Positioned end", "Stop start", "Stop end");
    assertEquals(expectedLog, m_log);

    // End the stop action this time, to check that the robot only stops once.
    m_log.clear();
    CommandScheduler.getInstance().schedule(command);
    runFor(4);
    assertEquals(expectedLog.subList(0, 3), m_log);
    CommandScheduler.getInstance().cancel(m_project.getActionCommand("Stop"));
    runFor(3);
    assertEquals(expectedLog, m_log);
    assertFalse(command.isScheduled());
  }
}
