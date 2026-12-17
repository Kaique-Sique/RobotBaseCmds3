
/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import static br.com.megazord7563.constants.RobotConstants.DRIVER_CONTROLLER_PORT;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;

/**
 * Main robot class responsible for initializing and coordinating
 * the robot framework.
 *
 * <p>Initializes the robot systems and controller interfaces,
 * executes the command scheduler and updates robot state logging.
 */
public class Robot extends LoggedOpModeRobot {

    /** Driver controller interface. */
    public final CommandGamepad driverController =
        new CommandGamepad(DRIVER_CONTROLLER_PORT);

    /**
     * Constructs the robot and initializes its systems.
     *
     * <p>Systems are initialized here to ensure all mechanisms are
     * registered before the scheduler starts executing periodic callbacks.
     */
    public Robot() {
        Systems.getInstance();
    }

    /**
     * Called periodically during every robot mode.
     *
     * <p>Runs the command scheduler, which handles registered commands,
     * triggers and periodic callbacks such as Systems.run().
     *
     * <p>Updates the robot state logging after scheduler execution.
     */
    @Override
    public void robotPeriodic() {

        // Execute the command scheduler.
        Scheduler.getDefault().run();

        // Update robot state logging.
        States.getInstance().log();
    }
}
