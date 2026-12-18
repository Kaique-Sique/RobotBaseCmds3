/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.command3.Scheduler;

import br.com.megazord7563.constants.RobotConstants;
import br.com.megazord7563.constants.RobotConstants.Mode;
import br.com.megazord7563.lib.framework.MechanismModel;
import br.com.megazord7563.lib.framework.RobotDSModes;
import br.com.megazord7563.lib.framework.RobotDSModes.DSMode;
import br.com.megazord7563.mechanisms.drive.Drive;

/**
 * Container responsible for constructing, registering and managing robot mechanisms.
 *
 * <p>Each mechanism builds itself through its own {@code create(Mode)} factory, which selects the
 * IO implementations for the configured robot mode: real hardware, simulation or log replay. To add
 * a mechanism, create it with its factory and pass it to {@link #register(MechanismModel)}.
 *
 * <p>Use {@link #getInstance()} to access the shared instance. It must first be obtained in the
 * {@code Robot} constructor (see {@code Robot#systems}), because the periodic callback is bound to
 * the scope that is active when it is registered.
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

        drive = register(Drive.create(currentMode));

        // Register the system periodic callback.
        Scheduler.getDefault().addPeriodic(this::run);
    }

    /**
     * Creates an instance with only the given mechanisms, without hardware or scheduler
     * registration. Used by unit tests; {@link #getDrive()} returns {@code null}.
     *
     * @param simulation whether to run simulation callbacks
     * @param testMechanisms mechanisms to register
     */
    Systems(boolean simulation, MechanismModel... testMechanisms) {
        this.simulation = simulation;
        this.drive = null;
        mechanisms.addAll(List.of(testMechanisms));
    }

    /**
     * Registers a mechanism in the system.
     *
     * @param <T> the mechanism type
     * @param mechanism the mechanism to register
     * @return the same mechanism, so it can be assigned in one statement
     */
    public <T extends MechanismModel> T register(T mechanism) {
        mechanisms.add(mechanism);
        return mechanism;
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
        run(RobotDSModes.getActiveMode());
    }

    /**
     * Runs one cycle for the given Driver Station mode.
     *
     * @param currentMode the mode to run in
     */
    void run(DSMode currentMode) {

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
