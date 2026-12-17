
/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import java.util.ArrayList;

import org.wpilib.command3.Scheduler;

import br.com.megazord7563.constants.RobotConstants;
import br.com.megazord7563.constants.RobotConstants.Mode;
import br.com.megazord7563.constants.TunerConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import br.com.megazord7563.lib.framework.RobotDSModes;
import br.com.megazord7563.lib.framework.RobotDSModes.DSMode;
import br.com.megazord7563.mechanisms.drive.Drive;
import br.com.megazord7563.mechanisms.drive.GyroIO;
import br.com.megazord7563.mechanisms.drive.GyroIOPigeon2;
import br.com.megazord7563.mechanisms.drive.ModuleIO;
import br.com.megazord7563.mechanisms.drive.ModuleIOSim;
import br.com.megazord7563.mechanisms.drive.ModuleIOTalonFX;

/**
 * Container responsible for constructing, registering and managing robot mechanisms.
 *
 * <p>IO implementations are selected according to the configured robot mode:
 * real hardware, simulation or log replay.
 *
 * <p>Use {@link #getInstance()} to access the shared instance.
 */
public final class Systems {

    /** Swerve drive mechanism. */
    private final Drive drive;

    /** Registered robot mechanisms. */
    private final ArrayList<MechanismModel> mechanisms = new ArrayList<>();

    /** Whether the robot is running in simulation. */
    private final boolean simulation;

    /** Previous Driver Station mode. */
    private DSMode lastMode = DSMode.DISABLED;

    /** Shared Systems instance. */
    private static Systems instance;

    /**
     * Returns the shared Systems instance.
     *
     * @return the Systems instance
     */
    public static Systems getInstance() {
        if (instance == null) {
            instance = new Systems(RobotConstants.CURRENT_MODE);
        }

        return instance;
    }

    /**
     * Constructs all robot mechanisms.
     *
     * @param currentMode the configured robot execution mode
     */
    private Systems(Mode currentMode) {

        simulation = currentMode == Mode.SIM;

        switch (currentMode) {

            case REAL:
                // Real robot: instantiate hardware IO implementations.
                drive = new Drive(
                    new GyroIOPigeon2(),
                    new ModuleIOTalonFX(TunerConstants.FrontLeft),
                    new ModuleIOTalonFX(TunerConstants.FrontRight),
                    new ModuleIOTalonFX(TunerConstants.BackLeft),
                    new ModuleIOTalonFX(TunerConstants.BackRight));
                break;

            case SIM:
                // Simulation: instantiate simulated IO implementations.
                drive = new Drive(
                    new GyroIO() {},
                    new ModuleIOSim(TunerConstants.FrontLeft),
                    new ModuleIOSim(TunerConstants.FrontRight),
                    new ModuleIOSim(TunerConstants.BackLeft),
                    new ModuleIOSim(TunerConstants.BackRight));
                break;

            default:
                // Log replay: use empty IO implementations.
                drive = new Drive(
                    new GyroIO() {},
                    new ModuleIO() {},
                    new ModuleIO() {},
                    new ModuleIO() {},
                    new ModuleIO() {});
                break;
        }

        register(drive);

        // Register the system periodic callback.
        Scheduler.getDefault().addPeriodic(this::run);
    }

    /**
     * Registers a mechanism in the system.
     *
     * @param mechanism the mechanism to register
     */
    public void register(MechanismModel mechanism) {
        mechanisms.add(mechanism);
    }

    /**
     * Returns the robot drive mechanism.
     *
     * @return the drive mechanism
     */
    public Drive getDrive() {
        return drive;
    }

    /**
     * Returns the current Driver Station mode.
     *
     * @return the current operational mode
     */
    public DSMode getCurrentMode() {
        return lastMode;
    }

    /** Runs all registered mechanisms and handles mode transitions. */
    public void run() {

        DSMode currentMode = RobotDSModes.getActiveMode();

        // Handle mode transitions before executing mechanism periodic methods.
        if (currentMode != lastMode) {
            handleModeTransition(lastMode, currentMode);
            lastMode = currentMode;
        }

        // Execute regular mechanism updates.
        mechanisms.forEach(MechanismModel::periodic);

        // Execute simulation-specific updates.
        if (simulation) {
            mechanisms.forEach(MechanismModel::simulationPeriodic);
        }
    }

    /**
     * Handles Driver Station mode transitions.
     *
     * @param previousMode the previous operational mode
     * @param currentMode the new operational mode
     */
    private void handleModeTransition(DSMode previousMode, DSMode currentMode) {

        if (!previousMode.isEnabled() && currentMode.isEnabled()) {

            // Robot transitions from disabled to enabled.
            mechanisms.forEach(MechanismModel::onEnable);

        } else if (previousMode.isEnabled() && !currentMode.isEnabled()) {

            // Robot transitions from enabled to disabled.
            mechanisms.forEach(MechanismModel::onDisable);

        } else if (previousMode.isEnabled() && currentMode.isEnabled()) {

            // Robot changes operational mode while remaining enabled.
            mechanisms.forEach(
                mechanism -> mechanism.onModeChange(previousMode, currentMode));
        }
    }
}
