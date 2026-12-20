/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.constants;

import java.util.List;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.math.util.Units;

/**
 * Constants used by {@link br.com.megazord7563.lib.ShootCalculator}: where the
 * fixed shooter sits on the robot, the field targets, the shot envelope and the
 * distance-based lookup tables.
 *
 * <p>Values marked 
 */
public final class CalculatorConstants {
    private CalculatorConstants() {
    }

    // ------------------------------------------------------------------
    // Shooter geometry
    // ------------------------------------------------------------------

    /** Shooter Y offset from the robot center, in meters (negative = right side). */
    public static final double kShooterOffsetYMeters = 0.2;

    /**
     * Height of the ball exit point above the floor, in meters. Only used for the 3D
     * visualization.
     */
    public static final double kShooterHeightMeters = 0.50;

    /**
     * Direction the shooter points relative to the robot front (0 = shoots forward,
     * 180 degrees = shoots backward).
     */
    public static final Rotation2d kShooterYawOnRobot = Rotation2d.ZERO;

    public static final Transform2d kRobotToShooter2d = new Transform2d(
            new Translation2d(0.0, kShooterOffsetYMeters),
            kShooterYawOnRobot);

    /** Same shooter position as {@link #kRobotToShooter2d}, with height. Used for AdvantageScope. */
    public static final Transform3d kRobotToShooter3d = new Transform3d(
            new Translation3d(
                    kRobotToShooter2d.getX(),
                    kRobotToShooter2d.getY(),
                    kShooterHeightMeters),
            new Rotation3d(0.0, 0.0, kShooterYawOnRobot.getRadians()));

    // ------------------------------------------------------------------
    // Field targets (blue alliance; flipped to red by the calculator)
    // ------------------------------------------------------------------

    /** Hub position, blue alliance side. */
    public static final Translation2d kHubCenter = new Translation2d(
            Units.inchesToMeters(182.11),
            Units.inchesToMeters(158.84));

    /**
     * Feed/corner positions to shoot into when not aiming at the hub, blue alliance
     * side. The calculator targets whichever one is closest to the robot.
     */
    public static final List<Translation2d> kCornerTargets = List.of(
            new Translation2d(1.0, 0.75),
            new Translation2d(1.0, 7.35));

    // ------------------------------------------------------------------
    // Shot envelope and corner shot
    // ------------------------------------------------------------------

    public static final double kMinDistanceMeters = 1.34;
    public static final double kMaxDistanceMeters = 5.60;

    /** Fixed hood angle for corner shots, in radians. TODO: tune. */
    public static final double kCornerHoodAngleRad = HoodConstants.HOOD_MAX_ANGLE_RAD;

    /** Flywheel speed subtracted from the interpolated speed for corner shots, in rps. */
    public static final double kCornerFlywheelSpeedOffsetRps = 10.0;

    // ------------------------------------------------------------------
    // Lookup tables (key: distance to target, in meters)
    // ------------------------------------------------------------------

    /** Distance (m) -> projectile time of flight (s). */
    public static final InterpolatingDoubleTreeMap kTimeOfFlightMap = new InterpolatingDoubleTreeMap();

    /** Distance (m) -> hood angle (rad). */
    public static final InterpolatingDoubleTreeMap kHoodAngleMap = new InterpolatingDoubleTreeMap();

    /** Distance (m) -> flywheel speed (rps). */
    public static final InterpolatingDoubleTreeMap kFlywheelSpeedMap = new InterpolatingDoubleTreeMap();

    static {
        putHoodDeg(1.0, 45 / 6);
        putHoodDeg(2.0, 45 / 6 * 2);
        putHoodDeg(3.0, 45 / 6 * 3);
        putHoodDeg(4.0, 45 / 6 * 4);
        putHoodDeg(5.0, 45 / 6 * 5);
        putHoodDeg(6.0, 45 / 6 * 6);

        kFlywheelSpeedMap.put(1.0, 48.2);
        kFlywheelSpeedMap.put(1.5, 51.5);
        kFlywheelSpeedMap.put(2.0, 53.6);
        kFlywheelSpeedMap.put(2.5, 56.8);
        kFlywheelSpeedMap.put(3.0, 58.2);
        kFlywheelSpeedMap.put(3.5, 62.5);
        kFlywheelSpeedMap.put(4.00, 66.00);
        kFlywheelSpeedMap.put(4.24, 63.66);
        kFlywheelSpeedMap.put(4.30, 63.10);
        kFlywheelSpeedMap.put(5.42, 71.38);
        kFlywheelSpeedMap.put(5.76, 71.67);

        kTimeOfFlightMap.put(1.0, 1.05);
        kTimeOfFlightMap.put(1.5, 1.00);
        kTimeOfFlightMap.put(2.0, 1.08);
        kTimeOfFlightMap.put(2.5, 1.09);
        kTimeOfFlightMap.put(3.0, 1.15);
        kTimeOfFlightMap.put(3.5, 1.08);
        kTimeOfFlightMap.put(4.0, 1.19);
        kTimeOfFlightMap.put(4.5, 1.25);
        kTimeOfFlightMap.put(5.0, 1.24);
        kTimeOfFlightMap.put(5.5, 1.26);
        kTimeOfFlightMap.put(6.0, 1.24);
    }

    /** Stores a hood angle given in degrees, converted to radians. */
    private static void putHoodDeg(double distanceMeters, double angleDeg) {
        kHoodAngleMap.put(distanceMeters, Units.degreesToRadians(angleDeg));
    }
}