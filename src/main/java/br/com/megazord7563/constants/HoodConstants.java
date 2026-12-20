/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.constants;

import com.ctre.phoenix6.CANBus;
import com.team254.lib.drivers.CanDeviceId;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Constants and hardware configuration for the
 * {@link br.com.megazord7563.mechanisms.shooter.hood.Hood} mechanism.
 *
 * <p>Values marked TODO are placeholders: measure or tune them on the real robot.
 */
public final class HoodConstants {
    private HoodConstants() {
    }

    /** CAN bus shared with the intake. */
    public static final CANBus CAN_BUS = IntakeConstants.CAN_BUS;

    public static final CanDeviceId HOOD_ID = new CanDeviceId(23, CAN_BUS);

    /** Mechanical gear ratio between the motor and the hood (15:1, one Kraken X44). */
    public static final double HOOD_GEAR_RATIO = 15.0;

    /** Equivalent WPILib motor model for the single-motor hood. */
    public static final DCMotor HOOD_MOTOR_MODEL = DCMotor.getKrakenX44(1);

    public static final double HOOD_LENGTH_METERS = 0.20;

    public static final double HOOD_MASS_KG = 2.5;

    /** Approximated slender-rod moment of inertia for the hood in kg*m^2. */
    public static final double HOOD_MOI_KG_M2 =
            (1.0 / 3.0) * HOOD_MASS_KG * HOOD_LENGTH_METERS * HOOD_LENGTH_METERS;

    /**
     * Minimum hood angle in radians. The Talon encoder reads 0 at power-up, so the hood must
     * rest on this hard stop when the robot boots.
     */
    public static final double HOOD_MIN_ANGLE_RAD = Units.degreesToRadians(0.0);

    public static final double HOOD_MAX_ANGLE_RAD = Units.degreesToRadians(45.0);

    /** Position error tolerance used to consider the hood at its goal, in radians. */
    public static final double HOOD_TOLERANCE_RAD = Units.degreesToRadians(1.5);

    /** Supply current limit for the hood motor in amps. */
    public static final double HOOD_SUPPLY_CURRENT_LIMIT_AMPS = 30.0;

    // ------------------------------------------------------------------
    // Homing
    // ------------------------------------------------------------------

    /** Angle the encoder is set to once the hood stalls against the hard stop, in radians. */
    public static final double HOOD_HOMED_RAD = HOOD_MIN_ANGLE_RAD;

    /**
     * Constant open-loop output used while homing, in the range [-1.0, 1.0]. The sign must
     * drive the hood toward the hard stop (negative if the stop is at the minimum angle).
     * TODO: tune on the real robot; raise slowly if the hood does not move.
     */
    public static final double HOOD_HOMING_OUTPUT = -0.08;

    /** Time after homing starts during which stall detection is ignored, in seconds. TODO: tune. */
    public static final double HOOD_HOMING_SPINUP_TIME_SEC = 0.25;

    /** Hood speed below which it is considered stalled, in rad/s. TODO: tune. */
    public static final double HOOD_HOMING_VELOCITY_THRESHOLD_RAD_PER_SEC = 0.1;

    /** Time the hood must stay stalled before the encoder is zeroed, in seconds. TODO: tune. */
    public static final double HOOD_HOMING_SETTLE_TIME_SEC = 0.25;

    // ------------------------------------------------------------------
    // 3D model
    // ------------------------------------------------------------------

    /** Lateral (Y) offset of the hood model at the reference angle, in meters. */
    public static final double HOOD_REFERENCE_OFFSET_Y_METERS = -0.265;

    /** Vertical (Z) offset of the hood model at the reference angle, in meters. */
    public static final double HOOD_REFERENCE_OFFSET_Z_METERS = 0.35;

    public static final double HOOD_ROTATION_SIGN = -1;

    /** Hood angle at which the 3D model was exported (its pose is {@code Pose3d.ZERO} there). */
    public static final double HOOD_REFERENCE_ANGLE_RAD = Units.degreesToRadians(45.0);

    // ------------------------------------------------------------------
    // Control
    // ------------------------------------------------------------------

    /**
     * Position gains in volts per radian of error (used by the simulation). The real motor
     * receives the same gains converted to volts per rotation.
     */
    public static final double HOOD_KP = 6.0;
    public static final double HOOD_KI = 0.0;
    public static final double HOOD_KD = 0.2;
}