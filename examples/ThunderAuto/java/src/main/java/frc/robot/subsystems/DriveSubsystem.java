package frc.robot.subsystems;

// Modified version of Drivetrain class from WPILib SwerveBot example.

import com.thunder.lib.trajectory.ThunderTrajectoryRunnerProperties;

import com.thunder.lib.trajectory.HolonomicDriveController;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.simulation.OnboardIMUSim;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;
import frc.robot.SwerveModule;

import static frc.robot.Constants.*;
import static frc.robot.Constants.DriveConstants.*;

public class DriveSubsystem extends SubsystemBase {
  private final Translation2d frontLeftLocation = new Translation2d(kModuleSpacingX / 2, kModuleSpacingY / 2);
  private final Translation2d frontRightLocation = new Translation2d(kModuleSpacingX / 2, -kModuleSpacingY / 2);
  private final Translation2d backLeftLocation = new Translation2d(-kModuleSpacingX / 2, kModuleSpacingY / 2);
  private final Translation2d backRightLocation = new Translation2d(-kModuleSpacingX / 2, -kModuleSpacingY / 2);

  private final SwerveModule frontLeft = new SwerveModule(kFLDriveMotorChannel, kFLTurningMotorChannel,
      kFLDriveEncoderChannelA, kFLDriveEncoderChannelB, kFLTurningEncoderChannelA, kFLTurningEncoderChannelB);
  private final SwerveModule frontRight = new SwerveModule(kFRDriveMotorChannel, kFRTurningMotorChannel,
      kFRDriveEncoderChannelA, kFRDriveEncoderChannelB, kFRTurningEncoderChannelA, kFRTurningEncoderChannelB);
  private final SwerveModule backLeft = new SwerveModule(kBLDriveMotorChannel, kBLTurningMotorChannel,
      kBLDriveEncoderChannelA, kBLDriveEncoderChannelB, kBLTurningEncoderChannelA, kBLTurningEncoderChannelB);
  private final SwerveModule backRight = new SwerveModule(kBRDriveMotorChannel, kBRTurningMotorChannel,
      kBRDriveEncoderChannelA, kBRDriveEncoderChannelB, kBRTurningEncoderChannelA, kBRTurningEncoderChannelB);

  private final OnboardIMU gyro = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
  private double simulatedYaw = 0.0; // radians

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);

  private final SwerveDriveOdometry odometry = new SwerveDriveOdometry(
      kinematics,
      gyro.getRotation2d(),
      getModulePositions());

  private boolean wasPoseSet = false;

  private Field2d field = new Field2d();

  private PIDController xController = new PIDController(3.25, 0.0, 0.0);
  private PIDController yController = new PIDController(3.25, 0.0, 0.0);
  private ProfiledPIDController thetaController = new ProfiledPIDController(8.0, 0.0, 0.0,
      // This profile is not important because ThunderAuto handles angular
      // acceleration limits. You should make sure these limits are >= those in
      // ThunderAuto so they don't interfere.
      new TrapezoidProfile.Constraints(
          kMaxAngularVelocity, kMaxAngularAcceleration));

  private HolonomicDriveController holonomicDriveController = new HolonomicDriveController(
      xController, yController, thetaController);

  private ThunderTrajectoryRunnerProperties trajectoryRunnerProperties = new ThunderTrajectoryRunnerProperties(
      this::getCurrentPose,
      this::setCurrentPose,
      this::setChassisVelocities,
      holonomicDriveController);

  public DriveSubsystem() {
    gyro.resetYaw();
  }

  /**
   * Gets the essential properties to run ThunderAuto trajectories on this
   * drivetrain.
   * 
   * @return The ThunderTrajectoryRunnerProperties for this drivetrain.
   */
  public ThunderTrajectoryRunnerProperties getTrajectoryRunnerProperties() {
    return trajectoryRunnerProperties;
  }

  /**
   * Method to drive the robot using joystick info.
   * 
   * When fieldRelative is true, xSpeed and ySpeed are relative to the field, from
   * the perspective of the current alliance station.
   *
   * @param xSpeed        Velocity along the x-axis. (Fwd is +)
   * @param ySpeed        Velocity along the y-axis. (Left is +)
   * @param rot           Angular velocity of the robot frame. (CCW is +)
   * @param fieldRelative Whether the provided x and y speeds are relative to the
   *                      field.
   */
  public void drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    ChassisVelocities velocities = new ChassisVelocities(xSpeed, ySpeed, rot);

    if (fieldRelative) {
      // The field's +X axis points toward the blue alliance wall, so invert the velocities when
      // controlling from the perspective of the blue driver station.
      // For testing, keep normal when no auto mode was run yet (pose was never set).
      if (MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.BLUE && wasPoseSet) {
        velocities.vx = -velocities.vx;
        velocities.vy = -velocities.vy;
      }

      velocities = velocities.toRobotRelative(getCurrentPose().getRotation());
    }

    setChassisVelocities(velocities.discretize(kPeriodSeconds));
  }

  private void setChassisVelocities(ChassisVelocities velocities) {
    // In simulation, update the gyro angle based on the chassis angular velocity.
    if (RobotBase.isSimulation()) {
      simulatedYaw += velocities.omega * kPeriodSeconds;
      OnboardIMUSim.setYaw(simulatedYaw);
    }

    SwerveModuleVelocity[] moduleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(
        kinematics.toSwerveModuleVelocities(velocities), kMaxVelocity);

    frontLeft.setDesiredVelocity(moduleVelocities[0]);
    frontRight.setDesiredVelocity(moduleVelocities[1]);
    backLeft.setDesiredVelocity(moduleVelocities[2]);
    backRight.setDesiredVelocity(moduleVelocities[3]);
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        frontLeft.getPosition(),
        frontRight.getPosition(),
        backLeft.getPosition(),
        backRight.getPosition()
    };
  }

  /** Updates the field relative position of the robot. */
  private void updateOdometry() {
    odometry.update(gyro.getRotation2d(), getModulePositions());
  }

  public Pose2d getCurrentPose() {
    return odometry.getPose();
  }

  public void setCurrentPose(Pose2d pose) {
    odometry.resetPosition(gyro.getRotation2d(), getModulePositions(), pose);

    // Important - reset controllers to prevent sudden jumps. ThunderLib does not do
    // this for you.
    xController.reset();
    yController.reset();
    thetaController.reset(pose.getRotation().getRadians());

    wasPoseSet = true;
  }

  public void sendFeedback() {
    field.setRobotPose(odometry.getPose());
    Telemetry.log("Field", field);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run

    updateOdometry();
    sendFeedback();
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
