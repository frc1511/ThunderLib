package com.thunder.lib.tests.commands;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;

import com.thunder.lib.commands.ThunderAutoModeCommand;

import org.wpilib.command2.CommandScheduler;

public class ThunderAutoModeCommandTestSuite extends CommandTestSuite {
  @Test
  void restartsAfterBeingCancelledTest() {
    registerLoggedAction("A", false);
    registerLoggedAction("B", true);

    ThunderAutoModeCommand command = new ThunderAutoModeCommand("TwoSteps", m_project, m_properties);

    CommandScheduler.getInstance().schedule(command);
    runFor(0.1);
    command.cancel();
    assertEquals(List.of("A start", "A end"), m_log);

    m_log.clear();
    registerLoggedAction("A", true);

    CommandScheduler.getInstance().schedule(command);
    runFor(0.2);
    assertEquals(List.of("A start", "A end", "B start", "B end"), m_log);
    assertFalse(command.isScheduled());
  }
}
