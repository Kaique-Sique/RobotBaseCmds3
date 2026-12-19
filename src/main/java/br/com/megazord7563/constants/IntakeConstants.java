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
 * Constants and hardware configuration for the
 * {@link br.com.megazord7563.mechanisms.intake.Intake}
 * subsystem running on SystemCore with WPILib 2027 alpha-8.
 */
public final class IntakeConstants {
    private IntakeConstants() {
    }

    /** SystemCore CAN bus instance bound to {@link CANPort#CAN_D1}. */
    public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_D1);

    /** CAN device identifier for the leader roller Kraken X60 motor. */
    public static final CanDeviceId ROLLERS_LEADER_ID = new CanDeviceId(20, CAN_BUS);

    /** CAN device identifier for the follower roller Kraken X60 motor. */
    public static final CanDeviceId ROLLERS_FOLLOWER_ID = new CanDeviceId(21, CAN_BUS);

    /** CAN device identifier for the pivot Kraken X60 motor. */
    public static final CanDeviceId PIVOT_ID = new CanDeviceId(22, CAN_BUS);

    /**
     * Mechanical gear ratio for the rollers (1:1 driven by two Kraken X60 motors).
     */
    public static final double ROLLERS_GEAR_RATIO = 1.0;

    /**
     * Mechanical gear ratio for the pivot arm (15:1 driven by one Kraken X60
     * motor).
     */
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
    public static final double PIVOT_MOI_KG_M2 = (1.0 / 3.0) * PIVOT_MASS_KG * PIVOT_LENGTH_METERS
            * PIVOT_LENGTH_METERS;

    /** Minimum allowed pivot angle in radians. */
    public static final double PIVOT_MIN_ANGLE_RAD = Units.degreesToRadians(0.0);

    /** Maximum allowed pivot angle in radians. */
    public static final double PIVOT_MAX_ANGLE_RAD = Units.degreesToRadians(120.0);

    /** Stowed pivot target angle in radians. */
    public static final double PIVOT_STOWED_RAD = Units.degreesToRadians(30.0);

    /** Deployed pivot target angle in radians for intaking and outtaking. */
    public static final double PIVOT_DEPLOYED_RAD = Units.degreesToRadians(120.0);

    /** Maximum distance the hopper extends from its stowed pose, in meters. */
    public static final double HOOPER_MAX_EXTENSION_METERS = 0.3;

    /** Intake pivot angles, in radians, at which the hopper displacement was measured. Ascending. */
    public static final double[] HOOPER_TABLE_ANGLE_RAD = {0.0, 0.2, 0.5, 1.0, 1.5, Units.degreesToRadians(120.0)};

    /** Hopper displacement in meters measured at each angle of {@link #HOOPER_TABLE_ANGLE_RAD}. */
    public static final double[] HOOPER_TABLE_DISPLACEMENT_METERS = {0.0, 0.05, 0.10, 0.21, 0.28, 0.30};

    /** Pivot angle at which the intake offset below was measured, in radians. */
    public static final double INTAKE_REFERENCE_ANGLE_RAD = Units.degreesToRadians(120.0);

    /** Lateral (Y) offset of the intake model at the reference angle, in meters. Zero at 0 rad. */
    public static final double INTAKE_REFERENCE_OFFSET_Y_METERS = -0.265;

    /** Vertical (Z) offset of the intake model at the reference angle, in meters. Zero at 0 rad. */
    public static final double INTAKE_REFERENCE_OFFSET_Z_METERS = 0.5;

    /** Set to -1.0 if the intake model rotates in the wrong direction. */
    public static final double INTAKE_ROTATION_SIGN = 1.0;


    /**
     * Position error tolerance used to consider the pivot at its goal, in radians.
     */
    public static final double PIVOT_TOLERANCE_RAD = Units.degreesToRadians(3.0);
    /**
     * Pivot angle assigned to the encoder when the arm rests on its hard stop at
     * the end of homing,
     * in radians. Must match the physical angle of that hard stop.
     */
    public static final double PIVOT_HOMED_RAD = PIVOT_MIN_ANGLE_RAD;

    /**
     * Rate at which the position setpoint moves while searching for the hard stop,
     * in rad/s. The
     * sign must move the arm toward the hard stop used for
     * {@link #PIVOT_HOMED_RAD}.
     */
    public static final double PIVOT_HOMING_RAMP_RAD_PER_SEC = -0.5; // CONFIRA O SINAL: deve ir em direcao ao batente de PIVOT_HOMED_RAD

    /**
     * Pivot speed below which the arm is considered stalled against the hard stop,
     * in rad/s. Must
     * be well below {@link #PIVOT_HOMING_RAMP_RAD_PER_SEC}, otherwise a moving arm
     * reads as stalled.
     */
    public static final double PIVOT_HOMING_VELOCITY_THRESHOLD_RAD_PER_SEC = 0.2;

    /**
     * Time the pivot must stay stalled before homing is considered done, in
     * seconds.
     */
    public static final double PIVOT_HOMING_SETTLE_TIME_SEC = 0.1;

    /**
     * Time ignored at the start of homing so the pivot can begin moving, in
     * seconds.
     */
    public static final double PIVOT_HOMING_SPINUP_TIME_SEC = 0.25;

    /** Target roller angular velocity during intaking, in radians per second. */
    public static final double ROLLERS_INTAKE_RAD_PER_SEC = 450.0;

    /** Target roller angular velocity during outtaking, in radians per second. */
    public static final double ROLLERS_OUTTAKE_RAD_PER_SEC = -350.0;

    /**
     * Target roller angular velocity while holding or stowed, in radians per
     * second.
     */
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