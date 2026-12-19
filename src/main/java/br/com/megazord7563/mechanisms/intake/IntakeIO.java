// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.intake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Defines the hardware interface for the intake mechanism {@link Intake}.
 *
 * <p>Provides methods for reading sensor data and controlling the rollers and pivot motors,
 * supporting both real hardware and simulation implementations.
 */
public interface IntakeIO {

    /**
     * Stores the intake mechanism's input data for logging and monitoring.
     *
     * <p>Automatically generates logging support through AdvantageKit.
     */
    @AutoLog
    public static class IntakeIOInputs {
        /** Whether the leader roller motor responded on the CAN bus. */
        public boolean rollersLeaderConnected = false;
        /** Leader roller angular position in radians. */
        public double rollersLeaderPositionRad = 0.0;
        /** Leader roller angular velocity in radians per second. */
        public double rollersLeaderVelocityRadPerSec = 0.0;
        /** Voltage applied to the leader roller motor. */
        public double rollersLeaderAppliedVolts = 0.0;
        /** Supply current drawn by the leader roller motor in amps. */
        public double rollersLeaderCurrentAmps = 0.0;

        /** Whether the follower roller motor responded on the CAN bus. */
        public boolean rollersFollowerConnected = false;
        /** Follower roller angular position in radians. */
        public double rollersFollowerPositionRad = 0.0;
        /** Follower roller angular velocity in radians per second. */
        public double rollersFollowerVelocityRadPerSec = 0.0;
        /** Voltage applied to the follower roller motor. */
        public double rollersFollowerAppliedVolts = 0.0;
        /** Supply current drawn by the follower roller motor in amps. */
        public double rollersFollowerCurrentAmps = 0.0;

        /** Whether the pivot motor responded on the CAN bus. */
        public boolean pivotConnected = false;
        /** Pivot angular velocity in radians per second. */
        public double pivotVelocityRadPerSec = 0.0;
        /** Pivot angular position in radians. */
        public double pivotPositionRad = 0.0;
        /** Voltage applied to the pivot motor. */
        public double pivotAppliedVolts = 0.0;
        /** Supply current drawn by the pivot motor in amps. */
        public double pivotCurrentAmps = 0.0;
    }

    /** Updates the input values with the latest data from the intake hardware. */
    public default void updateInputs(IntakeIOInputs inputs) {}

    /** Sets the rollers motor output using open-loop control in the range {@code [-1.0, 1.0]}. */
    public default void setRollersOpenLoop(double output) {}

    /** Sets the pivot motor output using open-loop control in the range {@code [-1.0, 1.0]}. */
    public default void setPivotOpenLoop(double output) {}

    /** Commands the rollers motor to run at the specified angular velocity in rad/s. */
    public default void setRollersVelocity(double velocityRadPerSec) {}

    /** Commands the pivot motor to move to the specified angular position in radians. */
    public default void setPivotPosition(Double positionRads) {}

    /** Enables brake neutral mode for the intake motors. */
    public default void setBrakeControl() {}

    /** Enables coast neutral mode for the intake motors. */
    public default void setCoastControl() {}

    /** Commands the pivot motor to move to the specified angular position in radians. */
    public default void setPivotPosition(double positionRad) {}

    /** Overwrites the pivot encoder so the current physical position reads {@code positionRad}. */
    public default void resetPivotPosition(double positionRad) {}
}