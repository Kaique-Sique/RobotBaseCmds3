// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.intake;

import static br.com.megazord7563.constants.IntakeConstants.*;
import static br.com.megazord7563.constants.RobotConstants.*;

import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SingleJointedArmSim;

/**
 * Physics-based simulation implementation of {@link IntakeIO} for WPILib 2027
 * alpha-8.
 */
public class IntakeIOSim implements IntakeIO {

    private final DCMotorSim rollersSim;
    private final SingleJointedArmSim pivotSim;

    private final PIDController rollersVelocityController = new PIDController(ROLLERS_KP, 0.0, 0.0);
    private final PIDController pivotPositionController = new PIDController(PIVOT_KP, PIVOT_KI, PIVOT_KD);
    private final ArmFeedforward pivotFeedforward = new ArmFeedforward(0.0, PIVOT_KG, 0.0);

    private boolean rollersClosedLoop = false;
    private double rollersTargetVelocity = 0.0;
    private double rollersAppliedVolts = 0.0;

    private boolean pivotClosedLoop = false;
    private double pivotTargetPositionRad = PIVOT_STOWED_RAD;
    private double pivotAppliedVolts = 0.0;

    /**
     * Constructs the simulated roller and pivot plants from the intake constants.
     */
    public IntakeIOSim() {
        var rollersPlant = Models.singleJointedArmFromPhysicalConstants(
                ROLLERS_MOTOR_MODEL, ROLLERS_MOI_KG_M2, ROLLERS_GEAR_RATIO);
        this.rollersSim = new DCMotorSim(rollersPlant, ROLLERS_MOTOR_MODEL);

        this.pivotSim = new SingleJointedArmSim(
                PIVOT_MOTOR_MODEL,
                PIVOT_GEAR_RATIO,
                PIVOT_MOI_KG_M2,
                PIVOT_LENGTH_METERS,
                PIVOT_MIN_ANGLE_RAD,
                PIVOT_MAX_ANGLE_RAD,
                true,
                PIVOT_STOWED_RAD);

        pivotPositionController.setTolerance(PIVOT_TOLERANCE_RAD);
    }

    /** Advances both physics models and populates the logged inputs. */
    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        if (rollersClosedLoop) {
            double ffVolts = ROLLERS_KV * rollersTargetVelocity;
            double pidVolts = rollersVelocityController.calculate(
                    rollersSim.getAngularVelocity(), rollersTargetVelocity);
            rollersAppliedVolts = Math.clamp(ffVolts + pidVolts, -12.0, 12.0);
        }

        if (pivotClosedLoop) {
            double pidVolts = pivotPositionController.calculate(pivotSim.getAngle(), pivotTargetPositionRad);
            double ffVolts = pivotFeedforward.calculate(pivotSim.getAngle(), 0.0);
            pivotAppliedVolts = Math.clamp(pidVolts + ffVolts, -12.0, 12.0);
        }

        rollersSim.setInputVoltage(rollersAppliedVolts);
        pivotSim.setInputVoltage(pivotAppliedVolts);

        rollersSim.update(LOOP_PERIOD_SECS);
        pivotSim.update(LOOP_PERIOD_SECS);

        double rollerPos = rollersSim.getAngularPosition();
        double rollerVel = rollersSim.getAngularVelocity();
        double rollerCurrent = rollersSim.getCurrentDraw();

        inputs.rollersLeaderConnected = true;
        inputs.rollersLeaderPositionRad = rollerPos;
        inputs.rollersLeaderVelocityRadPerSec = rollerVel;
        inputs.rollersLeaderAppliedVolts = rollersAppliedVolts;
        inputs.rollersLeaderCurrentAmps = rollerCurrent * 0.5;

        inputs.rollersFollowerConnected = true;
        inputs.rollersFollowerPositionRad = rollerPos;
        inputs.rollersFollowerVelocityRadPerSec = rollerVel;
        inputs.rollersFollowerAppliedVolts = rollersAppliedVolts;
        inputs.rollersFollowerCurrentAmps = rollerCurrent * 0.5;

        inputs.pivotConnected = true;
        inputs.pivotPositionRad = pivotSim.getAngle();
        inputs.pivotVelocityRadPerSec = pivotSim.getVelocity();
        inputs.pivotAppliedVolts = pivotAppliedVolts;
        inputs.pivotCurrentAmps = pivotSim.getCurrentDraw();
    }

    /** Applies open-loop voltage demand to the simulated rollers. */
    @Override
    public void setRollersOpenLoop(double output) {
        rollersClosedLoop = false;
        rollersAppliedVolts = Math.clamp(output, -1.0, 1.0) * 12.0;
    }

    /** Applies open-loop voltage demand to the simulated pivot. */
    @Override
    public void setPivotOpenLoop(double output) {
        pivotClosedLoop = false;
        pivotAppliedVolts = Math.clamp(output, -1.0, 1.0) * 12.0;
    }

    /** Enables closed-loop velocity simulation for the rollers. */
    @Override
    public void setRollersVelocity(double velocityRadPerSec) {
        rollersClosedLoop = true;
        rollersTargetVelocity = velocityRadPerSec;
    }

    /**
     * Enables closed-loop position simulation for the pivot, or drops to neutral if
     * {@code null}.
     */
    @Override
    public void setPivotPosition(Double positionRads) {
        if (positionRads == null) {
            pivotClosedLoop = false;
            pivotAppliedVolts = 0.0;
            return;
        }
        pivotClosedLoop = true;
        pivotTargetPositionRad = Math.clamp(positionRads, PIVOT_MIN_ANGLE_RAD, PIVOT_MAX_ANGLE_RAD);
    }

    /**
     * No-op in simulation: the simulated pivot encoder is absolute and the arm
     * stops at {@code
     * PIVOT_MIN_ANGLE_RAD}, which is the same angle homing assigns via
     * {@code PIVOT_HOMED_RAD}.
     */
    @Override
    public void resetPivotPosition(double positionRad) {
    }

    /** Stops the simulated intake motors by commanding zero output. */
    @Override
    public void setBrakeControl() {
        setRollersOpenLoop(0.0);
        setPivotOpenLoop(0.0);
    }

    /** Stops the simulated intake motors by commanding zero output. */
    @Override
    public void setCoastControl() {
        setRollersOpenLoop(0.0);
        setPivotOpenLoop(0.0);
    }
}