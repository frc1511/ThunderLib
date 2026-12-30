package frc.robot;

// Modified version of SwerveModule class from WPILib SwerveBot example.

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.framework.RobotBase;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.simulation.QuadratureEncoderSim;
import static frc.robot.Constants.*;
import static frc.robot.Constants.DriveConstants.*;

public class SwerveModule {
  private final PWMSparkMax driveMotor;
  private final PWMSparkMax turningMotor;

  private final QuadratureEncoder driveEncoder;
  private final QuadratureEncoder turningEncoder;

  private final QuadratureEncoderSim driveEncoderSim;
  private final QuadratureEncoderSim turningEncoderSim;

  // Gains are for example purposes only - must be determined for your own robot!
  private final PIDController drivePIDController = new PIDController(1, 0, 0);

  // Gains are for example purposes only - must be determined for your own robot!
  private final ProfiledPIDController turningPIDController = new ProfiledPIDController(
      1,
      0,
      0,
      new TrapezoidProfile.Constraints(kModuleMaxTurningVelocity, kModuleMaxTurningAcceleration));

  // Gains are for example purposes only - must be determined for your own robot!
  private final SimpleMotorFeedforward driveFeedforward = new SimpleMotorFeedforward(1, 3);
  private final SimpleMotorFeedforward turnFeedforward = new SimpleMotorFeedforward(1, 0.5);

  /**
   * Constructs a SwerveModule with a drive motor, turning motor, drive encoder
   * and turning encoder.
   *
   * @param driveMotorChannel      PWM output for the drive motor.
   * @param turningMotorChannel    PWM output for the turning motor.
   * @param driveEncoderChannelA   DIO input for the drive encoder channel A
   * @param driveEncoderChannelB   DIO input for the drive encoder channel B
   * @param turningEncoderChannelA DIO input for the turning encoder channel A
   * @param turningEncoderChannelB DIO input for the turning encoder channel B
   */
  public SwerveModule(
      int driveMotorChannel,
      int turningMotorChannel,
      int driveEncoderChannelA,
      int driveEncoderChannelB,
      int turningEncoderChannelA,
      int turningEncoderChannelB) {
    driveMotor = new PWMSparkMax(driveMotorChannel);
    turningMotor = new PWMSparkMax(turningMotorChannel);

    driveEncoder = new QuadratureEncoder(driveEncoderChannelA, driveEncoderChannelB);
    turningEncoder = new QuadratureEncoder(turningEncoderChannelA, turningEncoderChannelB);

    // Set the distance per pulse for the drive encoder. We can simply use the
    // distance traveled for one rotation of the wheel divided by the encoder
    // resolution.
    driveEncoder.setDistancePerPulse(
        2 * Math.PI * kWheelRadius / kEncoderResolution);

    // Set the distance (in this case, angle) in radians per pulse for the turning
    // encoder.
    // This is the the angle through an entire rotation (2 * pi) divided by the
    // encoder resolution.
    turningEncoder.setDistancePerPulse(2 * Math.PI / kEncoderResolution);

    driveEncoderSim = new QuadratureEncoderSim(driveEncoder);
    turningEncoderSim = new QuadratureEncoderSim(turningEncoder);

    // Limit the PID Controller's input range between -pi and pi and set the input
    // to be continuous.
    turningPIDController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /**
   * Returns the current state of the module.
   *
   * @return The current state of the module.
   */
  public SwerveModuleVelocity getVelocity() {
    return new SwerveModuleVelocity(
        driveEncoder.getRate(), new Rotation2d(turningEncoder.getDistance()));
  }

  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        driveEncoder.getDistance(), new Rotation2d(turningEncoder.getDistance()));
  }

  /**
   * Sets the desired state for the module.
   *
   * @param desiredVelocity Desired state with speed and angle.
   */
  public void setDesiredVelocity(SwerveModuleVelocity desiredVelocity) {
    if (RobotBase.isSimulation()) {
      setDesiredVelocitySim(desiredVelocity);
    } else {
      setDesiredVelocityReal(desiredVelocity);
    }
  }

  private void setDesiredVelocityReal(SwerveModuleVelocity desiredVelocity) {
    Rotation2d encoderRotation = new Rotation2d(turningEncoder.getDistance());

    // Optimize the desired velocity to avoid spinning further than 90 degrees
    desiredVelocity = desiredVelocity.optimize(encoderRotation);

    // Scale velocity by cosine of angle error. This scales down movement perpendicular
    // to the desired direction of travel that can occur when modules change
    // directions. This results in smoother driving.
    desiredVelocity = desiredVelocity.cosineScale(encoderRotation);

    // Calculate the drive output from the drive PID controller.

    final double driveOutput = drivePIDController.calculate(driveEncoder.getRate(),
        desiredVelocity.velocity);

    final double driveFeedforwardOutput = driveFeedforward.calculate(desiredVelocity.velocity);

    // Calculate the turning motor output from the turning PID controller.
    final double turnOutput = turningPIDController.calculate(
        turningEncoder.getDistance(), desiredVelocity.angle.getRadians());

    final double turnFeedforwardOutput = turnFeedforward.calculate(turningPIDController.getSetpoint().velocity);

    driveMotor.setVoltage(driveOutput + driveFeedforwardOutput);
    turningMotor.setVoltage(turnOutput + turnFeedforwardOutput);
  }

  private void setDesiredVelocitySim(SwerveModuleVelocity desiredVelocity) {
    Rotation2d encoderRotation = new Rotation2d(turningEncoder.getDistance());

    // Optimize the desired velocity to avoid spinning further than 90 degrees
    desiredVelocity = desiredVelocity.optimize(encoderRotation);

    // Scale velocity by cosine of angle error. This scales down movement perpendicular
    // to the desired direction of travel that can occur when modules change
    // directions. This results in smoother driving.
    desiredVelocity = desiredVelocity.cosineScale(encoderRotation);

    // Simulate setting the velocity and angle by directly setting the encoder values.
    driveEncoderSim.setRate(desiredVelocity.velocity);
    driveEncoderSim.setDistance(
        driveEncoder.getDistance() + desiredVelocity.velocity * kPeriodSeconds);
    turningEncoderSim.setDistance(desiredVelocity.angle.getRadians());
  }
}
