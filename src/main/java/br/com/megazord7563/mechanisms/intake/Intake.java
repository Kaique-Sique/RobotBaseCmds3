/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.intake;

import br.com.megazord7563.constants.IntakeConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import org.littletonrobotics.junction.Logger;

/**
 * Intake subsystem managing the dual-roller stage and articulated pivot arm.
 *
 * <p>Logs IO inputs through AdvantageKit and exposes goal state transitions for integration with
 * {@link MechanismModel} and Commands v3.
 */
public class Intake implements MechanismModel {
    /** High-level operating goals for the intake mechanism. */
    public enum Goal {
        STOW,
        INTAKE,
        OUTTAKE,
        IDLE
    }

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private Goal currentGoal = Goal.STOW;

    /** Creates a new {@link Intake} mechanism bound to the provided {@link IntakeIO}. */
    public Intake(IntakeIO io) {
        this.io = io;
    }

    /** Updates IO inputs, logs telemetry, and records the active goal. */
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        Logger.recordOutput("Intake/Goal", currentGoal);
    }

    /** Returns the currently requested {@link Goal}. */
    public Goal getGoal() {
        return currentGoal;
    }

    /** Returns the latest measured pivot angle in radians. */
    public double getPivotPositionRad() {
        return inputs.pivotPositionRad;
    }

    /** Checks whether the pivot is within {@link IntakeConstants#PIVOT_TOLERANCE_RAD} of target. */
    public boolean isPivotAtGoal(double targetRad) {
        return Math.abs(inputs.pivotPositionRad - targetRad) <= IntakeConstants.PIVOT_TOLERANCE_RAD;
    }

    /** Applies the outputs corresponding to {@code goal}. */
    public void setGoal(Goal goal) {
        this.currentGoal = goal;
        switch (goal) {
            case STOW -> {
                io.setPivotPosition(IntakeConstants.PIVOT_STOWED_RAD);
                io.setRollersVelocity(IntakeConstants.ROLLERS_HOLD_RAD_PER_SEC);
            }
            case INTAKE -> {
                io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
                io.setRollersVelocity(IntakeConstants.ROLLERS_INTAKE_RAD_PER_SEC);
            }
            case OUTTAKE -> {
                io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
                io.setRollersVelocity(IntakeConstants.ROLLERS_OUTTAKE_RAD_PER_SEC);
            }
            case IDLE -> {
                io.setRollersOpenLoop(0.0);
                io.setPivotOpenLoop(0.0);
            }
        }
    }

    /** Switches all intake motors to brake mode. */
    public void setBrakeMode() {
        io.setBrakeControl();
    }

    /** Switches all intake motors to coast mode. */
    public void setCoastMode() {
        io.setCoastControl();
    }
}