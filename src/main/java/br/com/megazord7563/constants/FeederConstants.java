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

/** Hardware and control constants for the {@link br.com.megazord7563.mechanisms.feeder.Feeder}. */
public final class FeederConstants {
    private FeederConstants() {}

    /** SystemCore CAN bus used by the feeder motors. */
    public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_D1);

    /** CAN identifier for the feeder leader Kraken X60. */
    public static final CanDeviceId LEADER_ID = new CanDeviceId(23, CAN_BUS);

    /** CAN identifier for the first feeder follower Kraken X60. */
    public static final CanDeviceId FOLLOWER_ONE_ID = new CanDeviceId(24, CAN_BUS);

    /** CAN identifier for the second feeder follower Kraken X60. */
    public static final CanDeviceId FOLLOWER_TWO_ID = new CanDeviceId(25, CAN_BUS);

    /** Roller gear ratio, expressed as motor rotations per roller rotation. */
    public static final double GEAR_RATIO = 1.0;

    /** Equivalent motor model for the three Kraken X60 motors. */
    public static final DCMotor MOTOR_MODEL = DCMotor.getKrakenX60(3);

    /** Estimated roller assembly moment of inertia in kg*m^2. */
    public static final double MOMENT_OF_INERTIA_KG_M2 = 0.008;

    /** Supply current limit applied to each feeder motor, in amps. */
    public static final double SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

    /** Initial open-loop output while feeding a game piece into the shooter. */
    public static final double SHOT_OUTPUT = 0.30;

    /** Initial open-loop output while ejecting a game piece from the feeder. */
    public static final double OUTTAKE_OUTPUT = -0.25;
}
