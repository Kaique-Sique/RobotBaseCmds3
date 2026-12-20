/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import static br.com.megazord7563.constants.RobotConstants.CURRENT_MODE;
import static br.com.megazord7563.constants.RobotConstants.DRIVER_CONTROLLER_PORT;
import static br.com.megazord7563.constants.RobotConstants.LOOP_PERIOD_SECS;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;

import br.com.megazord7563.lib.ShootCalculator;
import br.com.megazord7563.mechanisms.drive.Drive;
import br.com.megazord7563.mechanisms.intake.Intake;
import br.com.megazord7563.mechanisms.feeder.Feeder;
import br.com.megazord7563.mechanisms.launcher.Launcher;
import br.com.megazord7563.mechanisms.shooter.hood.Hood;

/**
 * Main robot class responsible for initializing and coordinating
 * the robot framework.
 *
 * <p>Configures the AdvantageKit logger, initializes the robot systems and controller
 * interfaces, executes the command scheduler and updates robot state logging.
 */
public class Robot extends LoggedOpModeRobot {

    /** Driver controller interface. */
    public final CommandGamepad driverController =
        new CommandGamepad(DRIVER_CONTROLLER_PORT);

    /**
     * Robot mechanisms. OpModes receive the {@code Robot} in their constructor and can reach every
     * mechanism through this field.
     */
    public final Systems systems;
    public final Drive drive;
    public final Intake intake;
    public final Hood hood;
    public final Feeder feeder;
    public final Launcher launcher;

    /**
     * Constructs the robot and initializes its systems.
     *
     * <p>The loop period is {@link br.com.megazord7563.constants.RobotConstants#LOOP_PERIOD_SECS},
     * so the real loop matches the value used by the drive and the simulation.
     *
     * <p>Systems are initialized here to ensure all mechanisms are registered before the scheduler
     * starts executing periodic callbacks.
     */
    public Robot() {
        super(LOOP_PERIOD_SECS);

        configureLogger();

        systems = Systems.getInstance();
        drive = systems.getDrive();
        intake = systems.getIntake();
        hood = systems.getHood();
        feeder = systems.getFeeder();
        launcher = systems.getLauncher();
    }

    /**
     * Sets up the AdvantageKit data receivers or replay source for the current mode, then starts
     * the logger. {@link LoggedOpModeRobot} does not start it.
     */
    private void configureLogger() {
        switch (CURRENT_MODE) {
            case REAL:
                // Real robot: log to a USB stick ("/U/logs") and to NetworkTables.
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case SIM:
                // Physics simulation: log to NetworkTables.
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case REPLAY:
                // Log replay: run as fast as possible and write a new log next to the source.
                setUseTiming(false);
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(
                    new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                break;
        }

        Logger.start();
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

        // Run mechanism periodic/lifecycle callbacks (not tied to any scheduler scope).
        systems.run();

        // Execute the command scheduler.
        Scheduler.getDefault().run();

        // Update robot state logging.
        States.getInstance().log();

        // Update Mechinisms 3d logging
        ReblitzMechanism3d.getInstance().log();

        // Calculate Shoot
        ShootCalculator.getInstance().calculateMovingShot();
    }
}