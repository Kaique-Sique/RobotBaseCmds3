/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import static br.com.megazord7563.constants.RobotConstants.*;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;

/**
 * 
 * Robot
 */
public class Robot extends LoggedOpModeRobot {
  // Controllers Instances
  public final CommandGamepad driverController =
      new CommandGamepad(DRIVER_CONTROLLER_PORT);

  public Robot() {}

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    Systems.getInstance().run();
    RobotState.getInstance().log();
  }
}
