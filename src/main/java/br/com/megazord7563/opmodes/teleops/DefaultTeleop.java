/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.opmodes.teleops;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import br.com.megazord7563.Robot;
import br.com.megazord7563.commands.drive.DriveCommands;
import br.com.megazord7563.constants.DriveConstants.DriveSpeedMode;
import br.com.megazord7563.mechanisms.drive.Drive;
import br.com.megazord7563.mechanisms.intake.Intake;
import br.com.megazord7563.mechanisms.intake.Intake.WantedState;
import br.com.megazord7563.mechanisms.shooter.hood.Hood;

/**
 * Default teleop mode: drives the robot with the driver controller and operate
 * basic system.
 */
@Teleop
public class DefaultTeleop implements OpMode {
  private final Robot robot;
  private final Drive drive;
  private final Intake intake;
  private final Hood hood;
  private final CommandGamepad driverController;

  public DefaultTeleop(Robot robot) {
    this.robot = robot;
    this.drive = this.robot.drive;
    this.intake = this.robot.intake;
    this.hood = this.robot.hood;
    this.driverController = this.robot.driverController;

    Trigger shootTrigger = new Trigger(driverController.rightTrigger(0.3));

    /*************************
     * Drive Triggers *
     *************************/

    // Drive with the joysticks whenever no other command is using the drive
    drive.setDefaultCommand(DriveCommands.joystickDrive(
        drive,
        driverController::getLeftY,
        driverController::getLeftX,
        driverController::getRightX,
        () -> driverController.leftStick().getAsBoolean()));

    driverController.leftBumper().and(shootTrigger.negate()).onTrue(
        drive.run(coro -> {
          drive.setCurrentDriveSpeedMode(DriveSpeedMode.SLOW);
        }).named("DriveMode_SLOW"));

    driverController.rightBumper().and(shootTrigger.negate()).onTrue(
        drive.run(coro -> {
          drive.setCurrentDriveSpeedMode(DriveSpeedMode.FAST);
        }).named("DriveMode_FAST"));

    driverController.leftBumper().and(
        driverController.rightBumper()).and(shootTrigger.negate()).onTrue(
            drive.run(coro -> {
              drive.setCurrentDriveSpeedMode(DriveSpeedMode.MAX);
            }).named("DriveMode_MAX"));

    shootTrigger.whileTrue(
        DriveCommands.driveOnShoot(drive,
            driverController::getLeftY,
            driverController::getLeftX));

    /*************************
     * Intake Triggers *
     *************************/
    // Hold the left trigger to intake; release to go back to the extended,
    // rollers-off state.
    // These commands have no requirements, so they never interrupt the intake state
    // machine.
    Trigger intakeButton = driverController.leftTrigger(0.3);
    Trigger IntakeHome = driverController.dpadUp();
    Trigger IntakeDeploy = driverController.dpadDown();
    Trigger outtakeButton = driverController.faceRight();
    Trigger enable = new Trigger(() -> RobotState.isEnabled());

    intakeButton.onTrue(
        Command.noRequirements(coro -> {
          intake.setWantedState(WantedState.INTAKE);
        }).named("Intake run"));

    outtakeButton.onTrue(
        Command.noRequirements(coro -> {
          intake.setWantedState(WantedState.OUTTAKE);
        }).named("Intake outtake"));

    outtakeButton.onFalse(
        Command.noRequirements(coro -> {
          intake.setWantedState(WantedState.IDLE);
        }).named("Intake IDLE"));

    intakeButton.onFalse(
        Command.noRequirements(coro -> {
          intake.setWantedState(WantedState.IDLE);
        }).named("Intake IDLE"));

    IntakeHome.onTrue(Command.noRequirements(coro -> {
      intake.setWantedState(WantedState.STOW);
    }).named("Intake STOW"));

    IntakeDeploy.onTrue(Command.noRequirements(coro -> {
      intake.setWantedState(WantedState.DEPLOY);
    }).named("Intake DEPLOY"));

    enable.onTrue(Command.noRequirements(coro -> {
      intake.setWantedState(WantedState.DEPLOY);
    }).named("Intake DEPLOY"));

    shootTrigger.onTrue(Command.noRequirements(coro -> {
      intake.setWantedState(WantedState.HOME);
    }).named("Intake HOME SHOOT"));

    shootTrigger.onFalse(Command.noRequirements(coro -> {
      intake.setWantedState(WantedState.DEPLOY);
    }).named("Intake DEPLOY"));

    /*************************
     * Hood Triggers *
     *************************/

    shootTrigger.onTrue(Command.noRequirements(coro -> {
      hood.setWantedState(br.com.megazord7563.mechanisms.shooter.hood.Hood.WantedState.SHOOTING);
    }).named("Hood SHOOT"));

    shootTrigger.onFalse(Command.noRequirements(coro -> {
      hood.setWantedState(br.com.megazord7563.mechanisms.shooter.hood.Hood.WantedState.HOME);
    }).named("Hood HOME"));
  }

  // Stop the drive when the robot is disabled
  @Override
  public void end() {
    drive.stop();
  }
}