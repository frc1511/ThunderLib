package com.thunder.lib.tests.auto;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;

import com.thunder.lib.auto.ThunderAutoProject;
import com.thunder.lib.auto.ThunderAutoSendableChooser;
import com.thunder.lib.auto.ThunderAutoSendableChooser.ChooserSelection;
import com.thunder.lib.tests.BaseTestSuite;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

public class ThunderAutoSendableChooserTestSuite extends BaseTestSuite {
  private static final int PORT = 15113;

  private final MockTunableBackend m_backend = new MockTunableBackend();

  private Set<String> getOptions(String key) {
    // Fails if there are any duplicates.
    return Set.of(m_backend.getValue("/" + key + "/options", String[].class));
  }

  private static void runRobotLoop() {
    CommandScheduler.getInstance().run();
    TunableRegistry.update();
  }

  /**
   * Choosers must follow remote updates, but only change on the main thread, when
   * the scheduler runs.
   *
   * This takes more than 10 seconds because projects ignore remote updates for
   * that long after they are created.
   */
  @Test
  void remoteUpdates() throws InterruptedException {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    TunableRegistry.reset();
    TunableRegistry.registerBackend("", m_backend);

    NetworkTableInstance robotInstance = NetworkTableInstance.getDefault();
    robotInstance.startServer("", "127.0.0.1", "", PORT);

    try (NetworkTableInstance editorInstance = NetworkTableInstance.create()) {
      ThunderAutoProject project = new ThunderAutoProject(TEST_RESOURCES_DIR + "/ThunderAuto/Commands.thunderauto");
      assertTrue(project.isLoaded());
      final long createdTime = System.nanoTime();

      ThunderAutoSendableChooser someChooser = new ThunderAutoSendableChooser("Some");
      someChooser.includeProjectSource(project);
      assertTrue(someChooser.addAutoModeFromProject("Commands", "TwoSteps"));
      assertTrue(someChooser.addCustomCommand("Custom", Commands.none()));

      ThunderAutoSendableChooser allChooser = new ThunderAutoSendableChooser("All");
      allChooser.includeProjectSource(project, true, true);

      runRobotLoop();
      assertEquals(Set.of("Do Nothing", "Custom", "TwoSteps"), getOptions("Some"));
      assertEquals(Set.of("Do Nothing", "TwoSteps", "WithStop"), getOptions("All"));

      editorInstance.startClient("ThunderLibTests");
      editorInstance.setServer("127.0.0.1", PORT);
      var statePublisher = editorInstance.getRawTopic("/ThunderAuto/Commands").publish("raw");
      var timestampPublisher = editorInstance.getStringTopic("/ThunderAuto/Timestamps/Commands").publish();

      Thread.sleep(Math.max(0, 10500 - (System.nanoTime() - createdTime) / 1000000));
      assertTrue(editorInstance.isConnected());

      // Remove the trajectory, and add an auto mode.
      Map<String, List<String>> autoModes = new TreeMap<>();
      autoModes.put("TwoSteps", List.of("A", "B"));
      autoModes.put("NewMode", List.of("A"));
      statePublisher.set(serializeState(autoModes));
      timestampPublisher.set("1");
      editorInstance.flush();
      Thread.sleep(500);

      TunableRegistry.update();
      assertEquals(Set.of("Do Nothing", "TwoSteps", "WithStop"), getOptions("All"));

      runRobotLoop();
      assertEquals(Set.of("Do Nothing", "Custom", "TwoSteps"), getOptions("Some"));
      assertEquals(Set.of("Do Nothing", "TwoSteps", "NewMode"), getOptions("All"));
      assertFalse(project.hasTrajectory("WithStop"));
      assertTrue(project.getTrajectory("WithStop").isEmpty());

      m_backend.setValue("/Some/selected", "TwoSteps");
      runRobotLoop();
      assertEquals(ChooserSelection.Type.AUTO_MODE, someChooser.getSelected().type);
      assertEquals("TwoSteps", someChooser.getSelected().itemName);

      // Remove the selected auto mode. It must not be used anymore, even if the
      // scheduler didn't run yet.
      autoModes.remove("TwoSteps");
      statePublisher.set(serializeState(autoModes));
      timestampPublisher.set("2");
      editorInstance.flush();
      Thread.sleep(500);

      assertEquals(ChooserSelection.Type.NONE, someChooser.getSelected().type);

      runRobotLoop();
      assertEquals(Set.of("Do Nothing", "Custom"), getOptions("Some"));
      assertEquals(Set.of("Do Nothing", "NewMode"), getOptions("All"));
    } finally {
      robotInstance.stopServer();
      TunableRegistry.reset();
      CommandScheduler.getInstance().unregisterAllSubsystems();
      DriverStationSim.resetData();
    }
  }

  /**
   * Makes the same data that ThunderAuto sends for a project that only has auto
   * modes with action steps. See
   * SerializeThunderAutoProjectStateForTransmission() in ThunderLibCore.
   */
  private static byte[] serializeState(Map<String, List<String>> autoModes) {
    ByteArrayOutputStream out = new ByteArrayOutputStream();

    // Header, with project version 2026.0
    out.writeBytes(new byte[] { 0x01, (byte) (2026 & 0xFF), (byte) (2026 >> 8), 0, 0 });
    writeChecksum(out, 0);

    // Trajectories
    int sectionStart = out.size();
    out.writeBytes(new byte[] { 0x02, 0 });
    writeChecksum(out, sectionStart);

    // Auto modes
    sectionStart = out.size();
    out.write(0x03);
    out.write(autoModes.size());
    autoModes.forEach((name, steps) -> {
      writeString(out, name);
      out.write(steps.size());
      for (String actionName : steps) {
        out.write(1); // Action step
        writeString(out, actionName);
      }
      out.writeBytes(new byte[8]); // Hash
    });
    writeChecksum(out, sectionStart);

    // Actions
    out.writeBytes(new byte[] { 0x04, 0 });
    out.writeBytes(new byte[8]); // Hash

    writeChecksum(out, 0);
    return out.toByteArray();
  }

  private static void writeString(ByteArrayOutputStream out, String str) {
    byte[] bytes = str.getBytes(StandardCharsets.UTF_8);
    out.write(bytes.length);
    out.writeBytes(bytes);
  }

  private static void writeChecksum(ByteArrayOutputStream out, int start) {
    byte[] bytes = out.toByteArray();
    int sum = 0;
    for (int i = start; i < bytes.length; i++) {
      sum += bytes[i];
    }
    out.write(sum);
  }
}
