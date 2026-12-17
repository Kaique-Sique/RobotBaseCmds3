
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
     * Gets the current enabled Driver Station mode.
     *
     * @return the current Driver Station mode, or DISABLED if the robot is not enabled
     */
    public static DSMode getActiveMode() {
        if (!RobotState.isEnabled()) {
            return DSMode.DISABLED;
        }

        if (RobotState.isAutonomousEnabled()) {
            return DSMode.AUTONOMOUS;
        }

        if (RobotState.isTeleopEnabled()) {
            return DSMode.TELEOP;
        }

        if (RobotState.isUtilityEnabled()) {
            return DSMode.UTILITY;
        }

        return DSMode.DISABLED;
    }
}
