package com.thunder.lib.tests.auto;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.Optional;

import com.thunder.lib.auto.ThunderAutoProject;
import com.thunder.lib.auto.ThunderAutoTrajectory;
import com.thunder.lib.tests.BaseTestSuite;
import com.thunder.lib.trajectory.FieldDimensions;
import com.thunder.lib.trajectory.FieldSymmetry;
import com.thunder.lib.trajectory.ThunderTrajectoryState;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class ThunderAutoProjectTestSuite extends BaseTestSuite {
  public static final double TRAJ_DOUBLE_TOLERANCE = 1e-2;

  @Test
  void unloadedProjectTest() {
    ThunderAutoProject project = new ThunderAutoProject(TEST_RESOURCES_DIR + "/ThunderAuto/DoesNotExist.thunderauto");

    assertFalse(project.isLoaded());
    assertEquals("", project.getName());
    assertFalse(project.hasAction("A"));
    assertNotNull(project.getActionCommand("A"));
    assertFalse(project.hasTrajectory("WithStop"));
    assertTrue(project.getTrajectory("WithStop").isEmpty());
    assertFalse(project.hasAutoMode("TwoSteps"));
    assertTrue(project.getAutoMode("TwoSteps").isEmpty());
    assertEquals(FieldSymmetry.NONE, project.getFieldSymmetry());
    assertEquals(0.0, project.getFieldDimensions().length);
    assertEquals(0.0, project.getFieldDimensions().width);
  }

  @Test
  void sampleOutsideOfTrajectoryTest() {
    ThunderAutoProject project = new ThunderAutoProject(TEST_RESOURCES_DIR + "/ThunderAuto/SimpleTrajectory.thunderauto");
    project.disableRemoteUpdates();
    ThunderAutoTrajectory trajectory = project.getTrajectory("MySimpleTrajectory").get();

    Pose2d initialPose = trajectory.getInitialState().getPose();
    Pose2d finalPose = trajectory.getFinalState().getPose();

    assertEquals(initialPose, trajectory.sample(-0.01).getPose());
    assertEquals(finalPose, trajectory.sample(trajectory.getDurationSeconds() + 0.02).getPose());
    assertEquals(finalPose, trajectory.sample(100).getPose());
  }

  @Test
  void simpleTrajectoryTest() {
    String projectPath = TEST_RESOURCES_DIR + "/ThunderAuto/SimpleTrajectory.thunderauto";
    ThunderAutoProject project = new ThunderAutoProject(projectPath);
    project.disableRemoteUpdates();

    assertTrue(project.isLoaded());
    assertEquals("SimpleTrajectory", project.getName());

    assertEquals(FieldSymmetry.ROTATIONAL, project.getFieldSymmetry());
    FieldDimensions fieldDimensions = project.getFieldDimensions();
    assertEquals(8.08, fieldDimensions.length, TRAJ_DOUBLE_TOLERANCE);
    assertEquals(17.55, fieldDimensions.width, TRAJ_DOUBLE_TOLERANCE);

    // The project places the points at (7.8, 6.7), (2.8, 6.7), and (2.8, 4.7)
    // relative to the corner of the field. ThunderLib converts them to WPILib's
    // coordinate system, which is relative to the center of the field and rotated
    // 180 degrees, so (7.8, 6.7) becomes (8.775 - 7.8, 4.04 - 6.7).

    String trajectoryName = "MySimpleTrajectory";
    assertTrue(project.hasTrajectory(trajectoryName));

    Optional<ThunderAutoTrajectory> trajectoryOptional = project.getTrajectory(trajectoryName);
    assertTrue(trajectoryOptional.isPresent());
    ThunderAutoTrajectory trajectory = trajectoryOptional.get();

    assertEquals(5.5, trajectory.getDurationSeconds(), TRAJ_DOUBLE_TOLERANCE);

    {
      ThunderTrajectoryState initialState = trajectory.getInitialState();

      assertEquals(0.0, initialState.getTimeSeconds(), TRAJ_DOUBLE_TOLERANCE);
      Pose2d pose = initialState.getPose();
      assertEquals(0.975, pose.getX(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(-2.66, pose.getY(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(180.0, Math.abs(pose.getRotation().getDegrees()), TRAJ_DOUBLE_TOLERANCE);
      ChassisVelocities chassisSpeeds = initialState.getChassisSpeeds();
      assertEquals(0.0, chassisSpeeds.vx, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.vy, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.omega, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, initialState.getLinearVelocityMetersPerSecond(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, initialState.getHeading().getDegrees(), TRAJ_DOUBLE_TOLERANCE);
    }

    {
      ThunderTrajectoryState finalState = trajectory.getFinalState();

      assertEquals(5.5, finalState.getTimeSeconds(), TRAJ_DOUBLE_TOLERANCE);
      Pose2d pose = finalState.getPose();
      assertEquals(5.975, pose.getX(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(-0.66, pose.getY(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, pose.getRotation().getDegrees(), TRAJ_DOUBLE_TOLERANCE);
      ChassisVelocities chassisSpeeds = finalState.getChassisSpeeds();
      assertEquals(0.0, chassisSpeeds.vx, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.vy, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.omega, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, finalState.getLinearVelocityMetersPerSecond(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(90.0, finalState.getHeading().getDegrees(), TRAJ_DOUBLE_TOLERANCE);
    }

    // Stop point
    {
      ThunderTrajectoryState stopState = trajectory.sample(3.5);

      assertEquals(3.5, stopState.getTimeSeconds(), TRAJ_DOUBLE_TOLERANCE);
      Pose2d pose = stopState.getPose();
      assertEquals(5.975, pose.getX(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(-2.66, pose.getY(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, pose.getRotation().getDegrees(), TRAJ_DOUBLE_TOLERANCE);
      ChassisVelocities chassisSpeeds = stopState.getChassisSpeeds();
      assertEquals(0.0, chassisSpeeds.vx, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.vy, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.omega, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, stopState.getLinearVelocityMetersPerSecond(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(90.0, stopState.getHeading().getDegrees(), TRAJ_DOUBLE_TOLERANCE);

      ArrayList<Double> stopTimes = trajectory.getStopTimes();
      assertEquals(1, stopTimes.size());
      double stopTime = stopTimes.get(0);
      assertEquals(3.5, stopTime, TRAJ_DOUBLE_TOLERANCE);

      Optional<String> stopActionName = trajectory.getStopAction(stopTime);
      assertTrue(stopActionName.isPresent());
      assertEquals("StopAction", stopActionName.get());
    }

    // Start action
    {
      Optional<String> startActionName = trajectory.getStartAction();
      assertTrue(startActionName.isPresent());
      assertEquals("StartAction", startActionName.get());
    }

    // End action
    {
      Optional<String> endActionName = trajectory.getEndAction();
      assertTrue(endActionName.isPresent());
      assertEquals("EndAction", endActionName.get());
    }

    // Positioned action
    {
      ArrayList<Double> actionTimes = trajectory.getActionTimes();
      assertEquals(1, actionTimes.size());
      double actionTime = actionTimes.get(0);
      assertEquals(1.75, actionTime, TRAJ_DOUBLE_TOLERANCE);

      HashSet<String> actionsAtTime = trajectory.getActionsAtTime(actionTime);
      assertEquals(1, actionsAtTime.size());
      String actionName = actionsAtTime.iterator().next();
      assertEquals("PositionedAction", actionName);
    }

    {
      ThunderTrajectoryState state = trajectory.sample(1.75);

      assertEquals(1.75, state.getTimeSeconds(), TRAJ_DOUBLE_TOLERANCE);
      Pose2d pose = state.getPose();
      assertEquals(0.975 + 2.5, pose.getX(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(-2.66, pose.getY(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(90.0, Math.abs(pose.getRotation().getDegrees()), 0.5);
      ChassisVelocities chassisSpeeds = state.getChassisSpeeds();
      assertEquals(2.0, chassisSpeeds.vx, TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, chassisSpeeds.vy, TRAJ_DOUBLE_TOLERANCE);
      assertTrue(Math.abs(chassisSpeeds.omega) > 0.0);
      assertEquals(2.0, state.getLinearVelocityMetersPerSecond(), TRAJ_DOUBLE_TOLERANCE);
      assertEquals(0.0, state.getHeading().getDegrees(), TRAJ_DOUBLE_TOLERANCE);
    }
  }
}
