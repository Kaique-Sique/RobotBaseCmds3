/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.shooter.hood;

import br.com.megazord7563.ReblitzMechanism3d;
import br.com.megazord7563.constants.HoodConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import br.com.megazord7563.util.LoggedTunableNumber;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Hood mechanism driven by a single Kraken X44 through a 15:1 reduction.
 *
 * <p>There is no state machine: other code calls {@link #setPosition(double)} or
 * {@link #setOpenLoop(double)} directly, or uses the command factories
 * {@link #positionCommand(double)} and {@link #openLoopCommand(DoubleSupplier)}.
 */
public class Hood implements MechanismModel {
    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
    private static final Translation3d HOOD_PIVOT = computePivot();

    private LoggedTunableNumber hoodposition = new LoggedTunableNumber("hood/angle", 0.0);

    /** Last position goal requested, in radians. */
    private double targetPositionRad = HoodConstants.HOOD_MIN_ANGLE_RAD;

    /**
     * Creates the hood.
     *
     * @param io hardware abstraction for the hood motor
     */
    public Hood(HoodIO io) {
        this.io = io;
    }

    /** Updates IO inputs and logs telemetry. */
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Hood", inputs);
        Logger.recordOutput("Hood/TargetPositionRad", targetPositionRad);
        Logger.recordOutput("Hood/PositionErrorRad", inputs.positionRad - targetPositionRad);
        Logger.recordOutput("Hood/AtGoal", isAtGoal());

        ReblitzMechanism3d.getInstance().setHoodPose3d(calculateHoodPose(hoodposition.getAsDouble()));
    }

    /** Solves {@code offset = P - R(angle) * P} for the pivot point {@code P}. */
    private static Translation3d computePivot() {
        double angle = HoodConstants.HOOD_ROTATION_SIGN * HoodConstants.HOOD_REFERENCE_ANGLE_RAD;
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double ty = HoodConstants.HOOD_REFERENCE_OFFSET_Y_METERS;
        double tz = HoodConstants.HOOD_REFERENCE_OFFSET_Z_METERS;
        double det = 2.0 - 2.0 * cos;

        double py = ((1.0 - cos) * ty - sin * tz) / det;
        double pz = (sin * ty + (1.0 - cos) * tz) / det;
        return new Translation3d(0.0, py, pz);
    }

    /**
     * Calculates the intake pose by rotating the model about its pivot axis,
     * relative to the angle
     * at which the model was exported. At that angle the pose is exactly
     * {@link Pose3d#ZERO}.
     *
     * @param angleRad current pivot angle in radians
     * @return updated intake pose
     */
    private Pose3d calculateHoodPose(double angleRad) {
        double clampedRad = Math.clamp(
                angleRad,
                HoodConstants.HOOD_MIN_ANGLE_RAD,
                HoodConstants.HOOD_MAX_ANGLE_RAD);

        Rotation3d rotation = new Rotation3d(HoodConstants.HOOD_ROTATION_SIGN * clampedRad, 0.0, 0.0);
        return new Pose3d(HOOD_PIVOT.minus(HOOD_PIVOT.rotateBy(rotation)), rotation);
    }

    // ------------------------------------------------------------------
    // Logged IO commands
    // ------------------------------------------------------------------

    /**
     * Moves the hood to {@code positionRad} using closed-loop position control. The goal is
     * clamped to the hood travel.
     */
    public void setPosition(double positionRad) {
        targetPositionRad = Math.clamp(
                positionRad, HoodConstants.HOOD_MIN_ANGLE_RAD, HoodConstants.HOOD_MAX_ANGLE_RAD);
        Logger.recordOutput("Hood/Setpoints/Mode", "POSITION");
        Logger.recordOutput("Hood/Setpoints/PositionRad", targetPositionRad);
        io.setPosition(targetPositionRad);
    }

    /** Drives the hood with open-loop output in the range {@code [-1.0, 1.0]}. */
    public void setOpenLoop(double output) {
        Logger.recordOutput("Hood/Setpoints/Mode", "OPEN_LOOP");
        Logger.recordOutput("Hood/Setpoints/OpenLoop", output);
        io.setOpenLoop(output);
    }

    // ------------------------------------------------------------------
    // Commands
    // ------------------------------------------------------------------

    /** Holds the hood at {@code positionRad} until the command is canceled. */
    public Command positionCommand(double positionRad) {
        return run(coroutine -> {
            while (true) {
                setPosition(positionRad);
                coroutine.yield();
            }
        })
                .named("Hood Position");
    }

    /** Drives the hood open loop from {@code output} until the command is canceled. */
    public Command openLoopCommand(DoubleSupplier output) {
        return run(coroutine -> {
            while (true) {
                setOpenLoop(output.getAsDouble());
                coroutine.yield();
            }
        })
                .named("Hood Open Loop");
    }

    // ------------------------------------------------------------------
    // Public API
    // ------------------------------------------------------------------

    /** Returns the latest measured hood angle in radians. */
    public double getPositionRad() {
        return inputs.positionRad;
    }

    /** Returns the last position goal requested, in radians. */
    public double getTargetPositionRad() {
        return targetPositionRad;
    }

    /** Returns {@code true} if the hood is within tolerance of {@code targetRad}. */
    public boolean isPositionAt(double targetRad) {
        return Math.abs(inputs.positionRad - targetRad) <= HoodConstants.HOOD_TOLERANCE_RAD;
    }

    /** Returns {@code true} if the hood is within tolerance of the last position goal. */
    public boolean isAtGoal() {
        return isPositionAt(targetPositionRad);
    }

    /** Overwrites the encoder so the current physical position reads {@code positionRad}. */
    public void resetPosition(double positionRad) {
        io.resetPosition(positionRad);
    }

    /** Switches the hood motor to brake mode. */
    public void setBrakeMode() {
        io.setBrakeControl();
    }

    /** Switches the hood motor to coast mode. */
    public void setCoastMode() {
        io.setCoastControl();
    }
}