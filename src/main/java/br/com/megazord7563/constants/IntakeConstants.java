/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.constants;

import com.ctre.phoenix6.CANBus;
import com.team254.lib.drivers.CanDeviceId;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Constants and hardware configuration for the {@link br.com.megazord7563.mechanisms.intake.Intake}
 * subsystem running on SystemCore with WPILib 2027 alpha-8.
 */
public final class IntakeConstants {
    private IntakeConstants() {}

    /** SystemCore CAN bus instance bound to {@link CANPort#CAN_D1}. */
    public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_D1);

    /** CAN device identifier for the leader roller Kraken X60 motor. */
    public static final CanDeviceId ROLLERS_LEADER_ID = new CanDeviceId(20, CAN_BUS);

    /** CAN device identifier for the follower roller Kraken X60 motor. */
    public static final CanDeviceId ROLLERS_FOLLOWER_ID = new CanDeviceId(21, CAN_BUS);

    /** CAN device identifier for the pivot Kraken X60 motor. */
    public static final CanDeviceId PIVOT_ID = new CanDeviceId(22, CAN_BUS);

    /** Mechanical gear ratio for the rollers (1:1 driven by two Kraken X60 motors). */
    public static final double ROLLERS_GEAR_RATIO = 1.0;

    /** Mechanical gear ratio for the pivot arm (15:1 driven by one Kraken X60 motor). */
    public static final double PIVOT_GEAR_RATIO = 15.0;

    /** Equivalent WPILib motor model for the dual-motor roller stage. */
    public static final DCMotor ROLLERS_MOTOR_MODEL = DCMotor.getKrakenX60(2);

    /** Equivalent WPILib motor model for the single-motor pivot stage. */
    public static final DCMotor PIVOT_MOTOR_MODEL = DCMotor.getKrakenX60(1);

    /** Moment of inertia for the roller assembly in kilogram-square meters. */
    public static final double ROLLERS_MOI_KG_M2 = 0.004;

    /** Effective pivot arm length in meters for simulation. */
    public static final double PIVOT_LENGTH_METERS = 0.35;

    /** Effective pivot arm mass in kilograms for simulation. */
    public static final double PIVOT_MASS_KG = 3.2;

    /** Approximated slender-rod moment of inertia for the pivot arm in kg*m^2. */
    public static final double PIVOT_MOI_KG_M2 =
            (1.0 / 3.0) * PIVOT_MASS_KG * PIVOT_LENGTH_METERS * PIVOT_LENGTH_METERS;

    /** Minimum allowed pivot angle in radians. */
    public static final double PIVOT_MIN_ANGLE_RAD = Units.degreesToRadians(0.0);

    /** Maximum allowed pivot angle in radians. */
    public static final double PIVOT_MAX_ANGLE_RAD = Units.degreesToRadians(110.0);

    /** Stowed pivot target angle in radians. */
    public static final double PIVOT_STOWED_RAD = Units.degreesToRadians(95.0);

    /** Deployed pivot target angle in radians for intaking and outtaking. */
    public static final double PIVOT_DEPLOYED_RAD = Units.degreesToRadians(5.0);

    /** Position error tolerance used to consider the pivot at its goal, in radians. */
    public static final double PIVOT_TOLERANCE_RAD = Units.degreesToRadians(3.0);

    /** Target roller angular velocity during intaking, in radians per second. */
    public static final double ROLLERS_INTAKE_RAD_PER_SEC = 450.0;

    /** Target roller angular velocity during outtaking, in radians per second. */
    public static final double ROLLERS_OUTTAKE_RAD_PER_SEC = -350.0;

    /** Target roller angular velocity while holding or stowed, in radians per second. */
    public static final double ROLLERS_HOLD_RAD_PER_SEC = 0.0;

    /** Proportional velocity gain for roller closed-loop control. */
    public static final double ROLLERS_KP = 0.05;

    /** Velocity feedforward gain for roller control, in volts per rad/s. */
    public static final double ROLLERS_KV = 0.018;

    /** Proportional position gain for pivot control. */
    public static final double PIVOT_KP = 18.0;

    /** Integral position gain for pivot control. */
    public static final double PIVOT_KI = 0.0;

    /** Derivative position gain for pivot control. */
    public static final double PIVOT_KD = 0.8;

    /** Gravity feedforward gain for the pivot arm, in volts. */
    public static final double PIVOT_KG = 0.35;

    /** Supply current limit applied to both roller Kraken X60 motors, in amps. */
    public static final double ROLLERS_SUPPLY_CURRENT_LIMIT_AMPS = 60.0;

    /** Supply current limit applied to the pivot Kraken X60 motor, in amps. */
    public static final double PIVOT_SUPPLY_CURRENT_LIMIT_AMPS = 50.0;
}