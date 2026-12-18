
/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.lib.framework;

import org.wpilib.driverstation.RobotState;

/**
 * Provides utilities for identifying the current Driver Station mode.
 *
 * <p>Each mode represents an operational state reported by the Driver Station.
 */
public final class RobotDSModes {

    private RobotDSModes() {
        // Prevent instantiation.
    }

    /** Represents the available Driver Station operational modes. */
    public enum DSMode {
        /** Robot is disabled. */
        DISABLED(false),

        /** Robot is operating under driver control. */
        TELEOP(true),

        /** Robot is executing an autonomous routine. */
        AUTONOMOUS(true),

        /** Robot is operating in utility mode. */
        UTILITY(true);

        private final boolean enabled;

        /**
         * Creates a Driver Station mode.
         *
         * @param enabled whether the mode allows robot operation
         */
        DSMode(boolean enabled) {
            this.enabled = enabled;
        }

        /**
         * Checks whether this mode allows robot operation.
         *
         * @return true if enabled, false otherwise
         */
        public boolean isEnabled() {
            return enabled;
        }
    }

    /**
     * Gets the current Driver Station mode.
     *
     * <p>If the robot is enabled in a state that matches no known mode ("none"), the robot is
     * treated as {@link DSMode#DISABLED}, so mechanisms never run enabled in an unknown mode.
     *
     * @return the current Driver Station mode, or DISABLED if the robot is not enabled
     */
    public static DSMode getActiveMode() {
        return resolve(
            RobotState.isEnabled(),
            RobotState.isAutonomousEnabled(),
            RobotState.isTeleopEnabled(),
            RobotState.isUtilityEnabled());
    }

    /**
     * Maps Driver Station flags to a mode. It has no hardware dependency, so it can be unit tested.
     *
     * @param enabled whether the robot is enabled
     * @param autonomous whether autonomous is enabled
     * @param teleop whether teleop is enabled
     * @param utility whether utility is enabled
     * @return the matching mode; DISABLED when not enabled or when no known mode matches
     */
    public static DSMode resolve(boolean enabled, boolean autonomous, boolean teleop, boolean utility) {
        if (!enabled) {
            return DSMode.DISABLED;
        }

        if (autonomous) {
            return DSMode.AUTONOMOUS;
        }

        if (teleop) {
            return DSMode.TELEOP;
        }

        if (utility) {
            return DSMode.UTILITY;
        }

        // Enabled, but no known mode ("none"): affirm DISABLED.
        return DSMode.DISABLED;
    }
}
