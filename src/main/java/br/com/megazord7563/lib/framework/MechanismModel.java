
/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.lib.framework;

import org.wpilib.command3.Mechanism;

/**
 * Defines the common behavior of every Megazord mechanism.
 *
 * <p>Mechanisms are registered in {@link br.com.megazord7563.Systems},
 * which manages their periodic execution and lifecycle callbacks.
 */
public interface MechanismModel extends Mechanism {

    /**
     * Called once per robot loop.
     *
     * <p>Use this method for sensor updates, logging and state management.
     */
    public default void periodic() {}

    /**
     * Called once per robot loop during simulation.
     *
     * <p>Use this method for simulation-specific updates.
     */
    public default void simulationPeriodic() {}

    /** Called when the robot transitions from disabled to enabled. */
    public default void onEnable() {}

    /** Called when the robot transitions from enabled to disabled. */
    public default void onDisable() {}

    /**
     * Called when the Driver Station mode changes while the robot remains enabled.
     *
     * @param previousMode the previous operational mode
     * @param currentMode the new operational mode
     */
    public default void onModeChange(
            RobotDSModes.DSMode previousMode,
            RobotDSModes.DSMode currentMode) {}

    /**
     * Returns the mechanism name used for logging and alerts.
     *
     * @return the mechanism name
     */
    public default String getMechanismName() {
        return getClass().getSimpleName();
    }
}
