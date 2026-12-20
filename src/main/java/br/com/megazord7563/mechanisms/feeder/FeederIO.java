// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.feeder;

import org.littletonrobotics.junction.AutoLog;

/** Defines the hardware interface for the feeder mechanism {@link Feeder}. */
public interface FeederIO {

    /** Stores feeder motor measurements for logging and monitoring. */
    @AutoLog
    public static class FeederIOInputs {
        /** Whether the leader motor is connected to the CAN bus. */
        public boolean leaderConnected = false;
        /** Leader motor position in radians. */
        public double leaderPositionRad = 0.0;
        /** Leader motor velocity in radians per second. */
        public double leaderVelocityRadPerSec = 0.0;
        /** Voltage applied to the leader motor. */
        public double leaderAppliedVolts = 0.0;
        /** Leader motor supply current in amps. */
        public double leaderCurrentAmps = 0.0;

        /** Whether the first follower motor is connected to the CAN bus. */
        public boolean followerOneConnected = false;
        /** First follower motor position in radians. */
        public double followerOnePositionRad = 0.0;
        /** First follower motor velocity in radians per second. */
        public double followerOneVelocityRadPerSec = 0.0;
        /** Voltage applied to the first follower motor. */
        public double followerOneAppliedVolts = 0.0;
        /** First follower motor supply current in amps. */
        public double followerOneCurrentAmps = 0.0;

        /** Whether the second follower motor is connected to the CAN bus. */
        public boolean followerTwoConnected = false;
        /** Second follower motor position in radians. */
        public double followerTwoPositionRad = 0.0;
        /** Second follower motor velocity in radians per second. */
        public double followerTwoVelocityRadPerSec = 0.0;
        /** Voltage applied to the second follower motor. */
        public double followerTwoAppliedVolts = 0.0;
        /** Second follower motor supply current in amps. */
        public double followerTwoCurrentAmps = 0.0;
    }

    /** Updates the input values with the latest data from the feeder hardware. */
    public default void updateInputs(FeederIOInputs inputs) {}

    /** Commands all feeder rollers with an output in the range {@code [-1.0, 1.0]}. */
    public default void setOutput(double output) {}
}
