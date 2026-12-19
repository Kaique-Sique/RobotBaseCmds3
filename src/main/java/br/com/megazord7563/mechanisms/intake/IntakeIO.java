// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.intake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Defines the hardware interface for the intake mechanism {@link Intake}. 
 *
 * <p>Provides methods for reading sensor data and controlling the rollers and
 * pivot motors, supporting both real hardware and simulation implementations.
 */
public interface IntakeIO {

    /**
     * Stores the intake mechanism's input data for logging and monitoring.
     *
     * <p>Automatically generates logging support through AdvantageKit.
     */
    @AutoLog
    public static class IntakeIOInputs {
        public boolean rollersConnected = false;
        public double rollersPositionRad = 0.0;
        public double rollersVelocityRadPerSec = 0.0;
        public double rollersAppliedVolts = 0.0;
        public double rollersurrentAmps = 0.0;

        public boolean pivotConnected = false;
        public double pivotVelocityRadPerSec = 0.0;
        public double pivotPositionRad = 0.0;
        public double pivotAppliedVolts = 0.0;
        public double pivotCurrentAmps = 0.0;
    }

    /** Updates the input values with the latest data from the intake hardware. */
    public default void updateInputs(IntakeIOInputs inputs) {
    }

    /** Sets the rollers motor output using open-loop control. */
    public default void setRollersOpenLoop(double output) {
    }

    /** Sets the pivot motor output using open-loop control. */
    public default void setPivotOpenLoop(double output) {
    }

    /** Commands the rollers motor to run at the specified angular velocity. */
    public default void setRollersVelocity(double velocityRadPerSec) {
    }

    /** Commands the pivot motor to move to the specified angular position. */
    public default void setPivotPosition(Double positionRads) {
    }
}