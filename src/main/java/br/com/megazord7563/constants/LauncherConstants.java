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

/** Hardware and control constants for the {@link br.com.megazord7563.mechanisms.launcher.Launcher}. */
public final class LauncherConstants {
    private LauncherConstants() {}

    /** SystemCore CAN bus shared by the robot mechanisms. */
    public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_D1);

    /** CAN identifier for the launcher flywheel leader Kraken X60. */
    public static final CanDeviceId LEADER_ID = new CanDeviceId(26, CAN_BUS);

    /** CAN identifier for the aligned flywheel follower Kraken X60. */
    public static final CanDeviceId ALIGNED_FOLLOWER_ID = new CanDeviceId(27, CAN_BUS);

    /** CAN identifier for the first opposed flywheel follower Kraken X60. */
    public static final CanDeviceId OPPOSED_FOLLOWER_ONE_ID = new CanDeviceId(28, CAN_BUS);

    /** CAN identifier for the second opposed flywheel follower Kraken X60. */
    public static final CanDeviceId OPPOSED_FOLLOWER_TWO_ID = new CanDeviceId(29, CAN_BUS);

    /** Mechanical gear ratio, expressed as motor rotations per flywheel rotation. */
    public static final double GEAR_RATIO = 1.0; // TODO: Verify the final flywheel gear ratio.

    /** Equivalent motor model for the four Kraken X60 flywheel motors. */
    public static final DCMotor MOTOR_MODEL = DCMotor.getKrakenX60(4);

    /** Estimated flywheel moment of inertia in kg*m^2. */
    public static final double MOMENT_OF_INERTIA_KG_M2 = 0.004; // TODO: Measure the flywheel inertia.

    /** Supply current limit applied to each launcher motor, in amps. */
    public static final double SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

    /** Low-speed flywheel target in rotations per second. */
    public static final double LOW_SPEED_RPS = 0.0; // TODO: Set the low-speed target.

    /** Shooting flywheel target in rotations per second. */
    public static final double SHOOT_RPS = 0.0; // TODO: Set the final shooting speed.

    // ------------------------------------------------------------------
    // Velocity PID and feedforward
    // ------------------------------------------------------------------

    /** Velocity proportional gain in volts per rotation per second. */
    public static final double VELOCITY_KP = 0.11; // TODO: Tune on the real flywheel.

    /** Velocity integral gain in volts per rotation. */
    public static final double VELOCITY_KI = 0.0;

    /** Velocity derivative gain in volts per rotation per second squared. */
    public static final double VELOCITY_KD = 0.0;

    /** Velocity feedforward gain in volts per rotation per second. */
    public static final double VELOCITY_KV = 0.12; // TODO: Characterize the real flywheel.
}
