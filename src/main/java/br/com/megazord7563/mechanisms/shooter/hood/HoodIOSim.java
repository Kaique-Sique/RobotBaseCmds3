// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.shooter.hood;

import static br.com.megazord7563.constants.HoodConstants.*;
import static br.com.megazord7563.constants.RobotConstants.*;

import org.wpilib.math.controller.PIDController;
import org.wpilib.simulation.SingleJointedArmSim;

/** Physics-based simulation implementation of {@link HoodIO}. */
public class HoodIOSim implements HoodIO {

    private final SingleJointedArmSim hoodSim;
    private final PIDController positionController = new PIDController(HOOD_KP, HOOD_KI, HOOD_KD);

    private boolean closedLoop = false;
    private double targetPositionRad = HOOD_MIN_ANGLE_RAD;
    private double appliedVolts = 0.0;

    /** Constructs the simulated hood plant from the hood constants. */
    public HoodIOSim() {
        this.hoodSim = new SingleJointedArmSim(
                HOOD_MOTOR_MODEL,
                HOOD_GEAR_RATIO,
                HOOD_MOI_KG_M2,
                HOOD_LENGTH_METERS,
                HOOD_MIN_ANGLE_RAD,
                HOOD_MAX_ANGLE_RAD,
                true,
                HOOD_MIN_ANGLE_RAD);

        positionController.setTolerance(HOOD_TOLERANCE_RAD);
    }

    /** Advances the physics model and populates the logged inputs. */
    @Override
    public void updateInputs(HoodIOInputs inputs) {
        if (closedLoop) {
            double pidVolts = positionController.calculate(hoodSim.getAngle(), targetPositionRad);
            appliedVolts = Math.clamp(pidVolts, -12.0, 12.0);
        }

        hoodSim.setInputVoltage(appliedVolts);
        hoodSim.update(LOOP_PERIOD_SECS);

        inputs.connected = true;
        inputs.positionRad = hoodSim.getAngle();
        inputs.velocityRadPerSec = hoodSim.getVelocity();
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = hoodSim.getCurrentDraw();
    }

    /** Applies open-loop voltage demand to the simulated hood. */
    @Override
    public void setOpenLoop(double output) {
        closedLoop = false;
        appliedVolts = Math.clamp(output, -1.0, 1.0) * 12.0;
    }

    /** Enables closed-loop position simulation for the hood. */
    @Override
    public void setPosition(double positionRad) {
        closedLoop = true;
        targetPositionRad = Math.clamp(positionRad, HOOD_MIN_ANGLE_RAD, HOOD_MAX_ANGLE_RAD);
    }

    /** No-op in simulation: the simulated encoder is absolute. */
    @Override
    public void resetPosition(double positionRad) {
    }

    /** Stops the simulated hood motor by commanding zero output. */
    @Override
    public void setBrakeControl() {
        setOpenLoop(0.0);
    }

    /** Stops the simulated hood motor by commanding zero output. */
    @Override
    public void setCoastControl() {
        setOpenLoop(0.0);
    }
}