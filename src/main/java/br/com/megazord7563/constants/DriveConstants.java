/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.constants;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

/** Constants for the drive mechanism. */
public final class DriveConstants {
  private DriveConstants() {}

  /**
   * How much the pose estimator trusts wheel odometry on the X and Y axes, as a standard deviation
   * in meters.
   *
   * <p>WPILib's estimator blends each vision measurement with the odometry estimate using the ratio
   * between these values and the vision standard deviations. Smaller values trust the wheels more,
   * so vision corrects the pose slowly. Larger values let a few camera frames override the wheels,
   * which makes the pose jitter.
   */
  public static final double ODOMETRY_XY_STD_METERS = 0.01;

  /**
   * How much the pose estimator trusts the odometry heading (wheels and gyro), as a standard
   * deviation in radians. Smaller values trust the gyro more than vision.
   */
  public static final double ODOMETRY_THETA_STD_RAD = 0.01;

  /**
   * DIAGNOSTIC ONLY, keep false. Mirrors the translation reported by wheel odometry (the same as
   * turning every module 180 degrees). It only compensates for a robot whose front is defined
   * differently from TunerConstants (+X = front, +Y = left). The correct fix is to define the front
   * consistently in one place (TunerConstants) instead of stacking a second inversion on top.
   * Leaving it true while the front is correct inverts the odometry.
   */
  public static final boolean ODOMETRY_INVERT_TRANSLATION = false;

  public static final double ANGLE_KP = 5.0;
  public static final double ANGLE_KD = 0.4;
  public static final double ANGLE_MAX_VELOCITY = 8.0;
  public static final double ANGLE_MAX_ACCELERATION = 20.0;
  public static final double FF_START_DELAY = 2.0; // Secs
  public static final double FF_RAMP_RATE = 0.1; // Volts/Sec
  public static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
  public static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

    /**
   * Maximum rate of change of the shaped joystick translation inputs, in normalized units per
   * second. 4.0 means going from 0 to full stick in 0.25 s. Smaller values give a softer start
   * and stop.
   */
  public static final double JOYSTICK_LINEAR_SLEW_RATE = 4.0;

  /** Maximum rate of change of the shaped joystick rotation input, in normalized units/s. */
  public static final double JOYSTICK_OMEGA_SLEW_RATE = 6.0;


  /** Driver speed presets, as a fraction of the maximum drive speed. */
  public enum DriveSpeedMode {
    /** 20% of the maximum speed, for precise movements. */
    SLOW(0.3),
    /** 40% of the maximum speed. */
    FAST(0.5),
    /** 60% of the maximum speed, the highest preset available to the driver. */
    MAX(0.65),
    /** 30% of the maximum speed, for better acurracy on shoot */
    SHOOTING(0.2);

    private final double speedMultiplier;

    DriveSpeedMode(double speedMultiplier) {
      this.speedMultiplier = speedMultiplier;
    }

    /**
     * Returns the multiplier applied to the maximum drive speed.
     *
     * @return the speed multiplier, from 0.0 to 1.0
     */
    public double getSpeedMultiplier() {
      return speedMultiplier;
    }
  }

  /**
   * Creates a PathPlanner holonomic drive controller. The translation gains apply to both the X and
   * Y axes, and the controller period is {@link RobotConstants#LOOP_PERIOD_SECS}.
   *
   * @param kPTranslation translation proportional gain
   * @param kITranslation translation integral gain
   * @param kDTranslation translation derivative gain
   * @param kPRotation rotation proportional gain
   * @param kIRotation rotation integral gain
   * @param kDRotation rotation derivative gain
   * @return a new {@link PPHolonomicDriveController}
   */
  public static PPHolonomicDriveController holonomicControllerConfig(
      double kPTranslation,
      double kITranslation,
      double kDTranslation,
      double kPRotation,
      double kIRotation,
      double kDRotation) {
    return new PPHolonomicDriveController(
        new PIDConstants(kPTranslation, kITranslation, kDTranslation),
        new PIDConstants(kPRotation, kIRotation, kDRotation),
        RobotConstants.LOOP_PERIOD_SECS);
  }
}