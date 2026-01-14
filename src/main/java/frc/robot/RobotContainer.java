// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.File;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem2;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import swervelib.SwerveInputStream;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.ShooterCommand;

public class RobotContainer {

  public final static CommandXboxController driverXbox = new CommandXboxController(0);
  // public final static CommandXboxController driverXbox2 = new CommandXboxController(1);

  public final static IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  public final static ShooterSubsystem2 ShooterSubsystem2 = new ShooterSubsystem2();

  // // The robot's subsystems and commands are defined here...

  public static final SwerveSubsystem drivebase = new SwerveSubsystem(new
  File(Filesystem.getDeployDirectory(),
  "swerve/maxSwerve"));

  // public final ShooterSubsystem shooter = new ShooterSubsystem();
  // public final FeederSubsystem feeder = new FeederSubsystem();

  /**
   * Converts driver input into a field-relative ChassisSpeeds that is controlled
   * by angular velocity.
   */

  SwerveInputStream driveAngularVelocity =
  SwerveInputStream.of(drivebase.getSwerveDrive(),
  () -> driverXbox.getLeftY() * -.6,
  () -> driverXbox.getLeftX() * -.6)
  .withControllerRotationAxis(() -> -driverXbox.getRightX() * 0.6)
  .deadband(OperatorConstants.DEADBAND)
  .scaleTranslation(0.8)
  .allianceRelativeControl(true);

  SwerveInputStream fastdrive =
  SwerveInputStream.of(drivebase.getSwerveDrive(),
  () -> driverXbox.getLeftY() * -1.2,
  () -> driverXbox.getLeftX() * -1.2)
  .withControllerRotationAxis(() -> -driverXbox.getRightX() * 0.8)
  .deadband(OperatorConstants.DEADBAND)
  .scaleTranslation(0.8)
  .allianceRelativeControl(true);

  SwerveInputStream driveDirectAngle =
  SwerveInputStream.of(drivebase.getSwerveDrive(),
  () -> driveAngularVelocity.copy().withControllerHeadingAxis(
  () -> -driverXbox.getRightX() * .6,
  () -> -driverXbox.getRightY())
  .headingWhile(true).get().vxMetersPerSecond,
  () -> driveAngularVelocity.copy().withControllerHeadingAxis(
  () -> -driverXbox.getRightX(),
  () -> -driverXbox.getRightY() * .6)
  .headingWhile(true).get().vyMetersPerSecond)
  .withControllerRotationAxis(() ->
  driveAngularVelocity.copy().withControllerHeadingAxis(
  () -> -driverXbox.getRightX(),
  () -> -driverXbox.getRightY())
  .headingWhile(true).get().omegaRadiansPerSecond * 1.3);

  /**
   * Clone's the angular velocity input stream and converts it to a robotRelative
   * input stream.
   */
  SwerveInputStream driveRobotOriented =
  driveAngularVelocity.copy().robotRelative(true)
  .allianceRelativeControl(false);

  SwerveInputStream driveAngularVelocityKeyboard =
  SwerveInputStream.of(drivebase.getSwerveDrive(),
  () -> -driverXbox.getLeftY(),
  () -> -driverXbox.getLeftX())
  .withControllerRotationAxis(() -> driverXbox.getRightX())
  .deadband(OperatorConstants.DEADBAND)
  .scaleTranslation(0.8)
  .allianceRelativeControl(true);

  // Derive the heading axis with math!
  SwerveInputStream driveDirectAngleKeyboard =
  driveAngularVelocityKeyboard.copy().withControllerHeadingAxis(
  () -> Math.sin(driverXbox.getRawAxis(2) * Math.PI) * (Math.PI * 2),
  () -> Math.cos(driverXbox.getRawAxis(2) * Math.PI) * (Math.PI *
  2))
  .headingWhile(false);

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {

    configureBindings();
    DriverStation.silenceJoystickConnectionWarning(true);

  }

  private void configureBindings() {

    @SuppressWarnings("unused")
    Command driveFieldOrientedDirectAngle =
    drivebase.driveFieldOriented(driveDirectAngle);

    Command driveFieldOrientedAnglularVelocity =
    drivebase.driveFieldOriented(driveAngularVelocity);
    @SuppressWarnings("unused")
    Command driveRobotOrientedAngularVelocity =
    drivebase.driveFieldOriented(driveRobotOriented);
    @SuppressWarnings("unused")
    Command driveFieldOrientedDirectAngleKeyboard =
    drivebase.driveFieldOriented(driveDirectAngleKeyboard);
    Command driveFieldOrientedAnglularVelocityKeyboard =
    drivebase.driveFieldOriented(driveAngularVelocityKeyboard);
    Command driveRobotOriented = Commands.run(() -> drivebase.drive(
    new ChassisSpeeds(-1.1 * driverXbox.getLeftY(), -0.8 * driverXbox.getLeftX(),
    -1.1 * driverXbox.getRightX())));

    Command fastdriveR = drivebase.driveFieldOriented(fastdrive);

    if (RobotBase.isSimulation()) {
    drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocityKeyboard);
    } else {
    drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
    }

    if (Robot.isSimulation()) {
    driverXbox.button(1).whileTrue(drivebase.sysIdDriveMotorCommand());
    }
    if (DriverStation.isTest()) {
    drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);

    driverXbox.x().whileTrue(Commands.runOnce(drivebase::lock,
    drivebase).repeatedly());
    driverXbox.y().whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
    driverXbox.start().onTrue((Commands.runOnce(drivebase::zeroGyro)));
    driverXbox.back().whileTrue(drivebase.centerModulesCommand());
    driverXbox.leftBumper().onTrue(Commands.none());
    driverXbox.rightBumper().onTrue(Commands.none());
    } else {
    driverXbox.a().onTrue((Commands.runOnce(drivebase::zeroGyro)));
    driverXbox.a().onTrue(Commands.runOnce(() -> drivebase.resetOdometry(new
    Pose2d())));

    driverXbox.leftTrigger(.04).whileTrue(Commands.runOnce(drivebase::lock,
    drivebase).andThen(driveRobotOriented));

    driverXbox.rightTrigger(.04).whileTrue(driveFieldOrientedDirectAngle)
    .whileTrue(Commands.runOnce(() ->
    drivebase.swerveDrive.setHeadingCorrection(true), drivebase));// fastdriveR
    driverXbox.rightTrigger(.04).whileFalse(fastdriveR);

    // Shooter binding


    // driverXbox.rightBumper().whileTrue(new ShootCommand(shooter));
    // driverXbox.leftBumper().whileTrue(new FeedCommand(feeder));

    driverXbox.leftBumper().whileTrue(new IntakeCommand(intakeSubsystem ,1));
    driverXbox.rightBumper().whileTrue(new IntakeCommand(intakeSubsystem ,-1));

    driverXbox.b().whileTrue(new ShooterCommand(ShooterSubsystem2 ,-1));

    
    }

  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // return null;
    // return Commands.run(()-> drivebase.driveFieldOriented(new ChassisSpeeds(1, 0,
    // 0.1))).withTimeout(1);

    return null;
    // return drivebase.getAutonomousCommand("left4");
    // return drivebase.getAutonomousCommand("right4");
    // return drivebase.getAutonomousCommand("center3");

  }

  public void setMotorBrake(boolean brake) {
    // drivebase.setMotorBrake(brake);
  }
}