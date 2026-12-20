// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.lib;

import static br.com.megazord7563.constants.CalculatorConstants.kCornerFlywheelSpeedOffsetRps;
import static br.com.megazord7563.constants.CalculatorConstants.kCornerHoodAngleRad;
import static br.com.megazord7563.constants.CalculatorConstants.kCornerTargets;
import static br.com.megazord7563.constants.CalculatorConstants.kFlywheelSpeedMap;
import static br.com.megazord7563.constants.CalculatorConstants.kHoodAngleMap;
import static br.com.megazord7563.constants.CalculatorConstants.kHubCenter;
import static br.com.megazord7563.constants.CalculatorConstants.kMaxDistanceMeters;
import static br.com.megazord7563.constants.CalculatorConstants.kMinDistanceMeters;
import static br.com.megazord7563.constants.CalculatorConstants.kRobotToShooter2d;
import static br.com.megazord7563.constants.CalculatorConstants.kShooterYawOnRobot;
import static br.com.megazord7563.constants.CalculatorConstants.kTimeOfFlightMap;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

import com.pathplanner.lib.util.FlippingUtil;

import br.com.megazord7563.States;

/**
 * Computes the robot heading, hood angle and flywheel speed needed to hit the
 * target while the robot is moving, compensating for shot time-of-flight.
 *
 * <p>
 * The shooter is fixed to the chassis (no turret), so aiming is done by
 * rotating
 * the whole robot. The calculator therefore outputs the <b>robot heading</b>
 * that
 * points the shooter at the target, plus the chassis angular velocity needed to
 * keep tracking it while the robot translates. Feed the heading to
 * {@code DriveCommands.joystickDriveAtAngle} and, optionally, the angular
 * velocity as a feedforward.
 *
 * <p>
 * This is a singleton: there is exactly one shot solution for the robot at any
 * given time.
 */
public class ShootCalculator {

    private static ShootCalculator instance;

    private final States robotState = States.getInstance();
    private boolean isHub = true;

    private Rotation2d robotHeading = new Rotation2d();
    private double chassisOmegaFeedforwardRadPerSec = 0.0;
    private double flywheelSpeedRps = 0.0;
    private double hoodAngleRad = 0.0;

    /**
     * Shot output. Allows automatic interpolation between two solutions.
     *
     * @param robotHeading                     field-relative heading the robot must
     *                                         have for the shooter to face the
     *                                         target
     * @param hoodPositionRad                  hood angle in radians
     * @param shootSpeedRps                    flywheel speed in rotations per
     *                                         second
     * @param chassisOmegaFeedforwardRadPerSec angular velocity the chassis needs to
     *                                         keep the shooter on target while the
     *                                         robot translates, in rad/s
     */
    public record ShootParameters(
            Rotation2d robotHeading,
            double hoodPositionRad,
            double shootSpeedRps,
            double chassisOmegaFeedforwardRadPerSec) {

        public static ShootParameters interpolate(ShootParameters start, ShootParameters end, double t) {
            return new ShootParameters(
                    interpolateAngle(start.robotHeading(), end.robotHeading(), t),
                    MathUtil.lerp(start.hoodPositionRad(), end.hoodPositionRad(), t),
                    MathUtil.lerp(start.shootSpeedRps(), end.shootSpeedRps(), t),
                    MathUtil.lerp(
                            start.chassisOmegaFeedforwardRadPerSec(), end.chassisOmegaFeedforwardRadPerSec(), t));
        }
    }

    private ShootCalculator() {
    }

    public static ShootCalculator getInstance() {
        if (instance == null) {
            instance = new ShootCalculator();
        }
        return instance;
    }

    /**
     * Convenience overload that pulls the current pose and field-relative chassis
     * velocities straight from {@link States}.
     */
    public ShootParameters calculateMovingShot() {
        return calculateMovingShot(robotState.getRobotPose(), robotState.getFieldVelocity());
    }

    /**
     * Calculates the shot parameters compensating for robot motion (iteration +
     * interpolation).
     *
     * <p>
     * Because the shooter is fixed, the shooter's position on the field depends on
     * the heading the robot will have, which in turn depends on where the shooter
     * is. The loop solves both together: each iteration places the shooter using
     * the heading from the previous one.
     */
    public ShootParameters calculateMovingShot(Pose2d robotPose, ChassisVelocities fieldVelocities) {
        Translation2d target = getTargetTranslation(robotPose.getTranslation());

        // 1. Initial distance/time-of-flight estimate.
        double distance = clampToShotEnvelope(robotPose.getTranslation().getDistance(target));
        double timeOfFlight = kTimeOfFlightMap.get(distance);

        Rotation2d aimedHeading = robotPose.getRotation();
        Pose2d futureShooterPose = robotPose.transformBy(kRobotToShooter2d);
        Translation2d shooterToTarget = target.minus(futureShooterPose.getTranslation());

        // 2. Iterate to converge on where the shooter will be, and which way the
        // robot must face, once the shot arrives.
        for (int i = 0; i < 8; i++) {
            Translation2d robotDisplacement = new Translation2d(
                    fieldVelocities.vx * timeOfFlight,
                    fieldVelocities.vy * timeOfFlight);

            // Future robot pose: moved by its velocity, already facing the target.
            Pose2d futureRobotPose = new Pose2d(
                    robotPose.getTranslation().plus(robotDisplacement),
                    aimedHeading);
            futureShooterPose = futureRobotPose.transformBy(kRobotToShooter2d);

            shooterToTarget = target.minus(futureShooterPose.getTranslation());
            distance = clampToShotEnvelope(shooterToTarget.getNorm());
            timeOfFlight = kTimeOfFlightMap.get(distance);

            // The shooter points along its own yaw on the robot, so the robot heading
            // is the bearing to the target minus that yaw. getAngle() is empty when the
            // vector is zero; in that case keep the previous heading.
            Rotation2d previousHeading = aimedHeading;
            aimedHeading = shooterToTarget.getAngle()
                    .map(bearing -> angleDifference(bearing, kShooterYawOnRobot))
                    .orElse(previousHeading);
        }

        // 3. Angular velocity needed to keep the bearing to the target while the
        // robot translates: d(bearing)/dt = (ry*vx - rx*vy) / |r|^2, with r the
        // shooter-to-target vector and v the field-relative robot velocity.
        double rSquared = Math.max(shooterToTarget.getX() * shooterToTarget.getX()
                + shooterToTarget.getY() * shooterToTarget.getY(), 1e-6);
        double omegaFeedforward = (shooterToTarget.getY() * fieldVelocities.vx
                - shooterToTarget.getX() * fieldVelocities.vy) / rSquared;

        double finalHood = isHub ? kHoodAngleMap.get(distance) : kCornerHoodAngleRad;
        double finalSpeed = kFlywheelSpeedMap.get(distance)
                - (isHub ? 0.0 : kCornerFlywheelSpeedOffsetRps);

        robotHeading = aimedHeading;
        chassisOmegaFeedforwardRadPerSec = omegaFeedforward;
        flywheelSpeedRps = finalSpeed;
        hoodAngleRad = finalHood;

        // Shooter position/direction on the robot (now) and where it will be when the
        // shot lands.
        Pose2d shooterPose = robotPose.transformBy(kRobotToShooter2d);
        Transform2d forward = new Transform2d(new Translation2d(0.6, 0.0), Rotation2d.ZERO);

        Logger.recordOutput("ShootCalculator/Distance", distance);
        Logger.recordOutput("ShootCalculator/TimeOfFlight", timeOfFlight);
        Logger.recordOutput("ShootCalculator/IsHub", isHub);
        Logger.recordOutput("ShootCalculator/Target", target);
        Logger.recordOutput("ShootCalculator/RobotHeadingRad", aimedHeading.getRadians());
        Logger.recordOutput("ShootCalculator/HeadingErrorRad",
                angleDifference(aimedHeading, robotPose.getRotation()).getRadians());
        Logger.recordOutput("ShootCalculator/OmegaFeedforwardRadPerSec", omegaFeedforward);
        Logger.recordOutput("ShootCalculator/HoodAngleRad", finalHood);
        Logger.recordOutput("ShootCalculator/FlywheelSpeedRps", finalSpeed);
        Logger.recordOutput("ShootCalculator/ShooterPose", shooterPose);
        Logger.recordOutput("ShootCalculator/ShooterDirection",
                new Pose2d[] { shooterPose, shooterPose.transformBy(forward) });
        Logger.recordOutput("ShootCalculator/PredictedShooterPose", futureShooterPose);
        Logger.recordOutput("ShootCalculator/AimLine",
                new Pose2d[] { futureShooterPose, new Pose2d(target, Rotation2d.ZERO) });

        return new ShootParameters(aimedHeading, finalHood, finalSpeed, omegaFeedforward);
    }

    private static double clampToShotEnvelope(double distanceMeters) {
        return Math.clamp(distanceMeters, kMinDistanceMeters, kMaxDistanceMeters);
    }

    /** Returns {@code a - b}, wrapped to [-pi, pi]. */
    private static Rotation2d angleDifference(Rotation2d a, Rotation2d b) {
        return new Rotation2d(MathUtil.angleModulus(a.getRadians() - b.getRadians()));
    }

    /** Interpolates between two angles along the shortest path. */
    private static Rotation2d interpolateAngle(Rotation2d start, Rotation2d end, double t) {
        double delta = angleDifference(end, start).getRadians();
        return new Rotation2d(start.getRadians() + delta * t);
    }

    /** Last computed field-relative robot heading that aims the shooter. */
    public Rotation2d getRobotHeading() {
        return robotHeading;
    }

    /** Last computed chassis angular velocity feedforward, in rad/s. */
    public double getChassisOmegaFeedforwardRadPerSec() {
        return chassisOmegaFeedforwardRadPerSec;
    }

    /** Last computed hood angle, in radians. */
    public double getHoodAngleRad() {
        return hoodAngleRad;
    }

    /** Last computed flywheel speed, in rotations per second. */
    public double getFlywheelSpeedRps() {
        return flywheelSpeedRps;
    }

    /**
     * Current shot target: the hub when {@link #aimToHub} is true, otherwise
     * whichever corner target is closest to the robot right now. Both are defined
     * blue-side in {@code CalculatorConstants} and flipped to the red side here
     * once the current alliance is known.
     */
    public Translation2d getTargetTranslation() {
        return getTargetTranslation(robotState.getRobotPose().getTranslation());
    }

    private Translation2d getTargetTranslation(Translation2d robotTranslation) {
        isHub = !robotState.isInsideNeutralShootingZone();
        boolean isRedAlliance = MatchState.getAlliance()
                .filter(alliance -> alliance == Alliance.RED)
                .isPresent();

        if (isHub) {
            return isRedAlliance ? FlippingUtil.flipFieldPosition(kHubCenter) : kHubCenter;
        }

        return robotTranslation.nearest(allianceCornerTargets(isRedAlliance));
    }

    private static List<Translation2d> allianceCornerTargets(boolean isRedAlliance) {
        if (!isRedAlliance) {
            return kCornerTargets;
        }

        List<Translation2d> flipped = new ArrayList<>(kCornerTargets.size());
        for (Translation2d blueSideCorner : kCornerTargets) {
            flipped.add(FlippingUtil.flipFieldPosition(blueSideCorner));
        }
        return flipped;
    }

    /**
     * @return true when aiming at the hub (interpolated hood angle and full
     *         flywheel speed), false when shooting at the closest corner target
     *         with the fixed, lower-speed shot.
     */
    public boolean aimToHub() {
        return isHub;
    }
}