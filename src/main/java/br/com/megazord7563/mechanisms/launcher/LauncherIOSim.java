// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package br.com.megazord7563.mechanisms.launcher;

import static br.com.megazord7563.constants.LauncherConstants.*;
import static br.com.megazord7563.constants.RobotConstants.LOOP_PERIOD_SECS;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;

/** Physics-based simulation implementation of {@link LauncherIO}. */
public class LauncherIOSim implements LauncherIO {

    private final DCMotorSim flywheelSim;
    private final PIDController velocityController =
            new PIDController(VELOCITY_KP, VELOCITY_KI, VELOCITY_KD);

    private double targetVelocityRps = 0.0;
    private double appliedVolts = 0.0;

    /** Constructs the simulated flywheel plant from the launcher constants. */
    public LauncherIOSim() {
        var plant = Models.singleJointedArmFromPhysicalConstants(
                MOTOR_MODEL, MOMENT_OF_INERTIA_KG_M2, GEAR_RATIO);
        flywheelSim = new DCMotorSim(plant, MOTOR_MODEL);
    }

    /** Advances the flywheel simulation and populates the logged inputs. */
    @Override
    public void updateInputs(LauncherIOInputs inputs) {
        double measuredVelocityRps = Units.radiansToRotations(flywheelSim.getAngularVelocity());
        double pidVolts = velocityController.calculate(measuredVelocityRps, targetVelocityRps);
        double feedforwardVolts = VELOCITY_KV * targetVelocityRps;
        appliedVolts = Math.clamp(pidVolts + feedforwardVolts, -12.0, 12.0);

        flywheelSim.setInputVoltage(appliedVolts);
        flywheelSim.update(LOOP_PERIOD_SECS);

        double positionRot = Units.radiansToRotations(flywheelSim.getAngularPosition());
        double velocityRps = Units.radiansToRotations(flywheelSim.getAngularVelocity());
        double currentPerMotor = flywheelSim.getCurrentDraw() / 4.0;

        inputs.leaderConnected = true;
        inputs.leaderPositionRot = positionRot;
        inputs.leaderVelocityRps = velocityRps;
        inputs.leaderAppliedVolts = appliedVolts;
        inputs.leaderCurrentAmps = currentPerMotor;

        inputs.alignedFollowerConnected = true;
        inputs.alignedFollowerPositionRot = positionRot;
        inputs.alignedFollowerVelocityRps = velocityRps;
        inputs.alignedFollowerAppliedVolts = appliedVolts;
        inputs.alignedFollowerCurrentAmps = currentPerMotor;

        inputs.opposedFollowerOneConnected = true;
        inputs.opposedFollowerOnePositionRot = positionRot;
        inputs.opposedFollowerOneVelocityRps = velocityRps;
        inputs.opposedFollowerOneAppliedVolts = -appliedVolts;
        inputs.opposedFollowerOneCurrentAmps = currentPerMotor;

        inputs.opposedFollowerTwoConnected = true;
        inputs.opposedFollowerTwoPositionRot = positionRot;
        inputs.opposedFollowerTwoVelocityRps = velocityRps;
        inputs.opposedFollowerTwoAppliedVolts = -appliedVolts;
        inputs.opposedFollowerTwoCurrentAmps = currentPerMotor;
    }

    /** Sets the target flywheel velocity for the simulated closed-loop controller. */
    @Override
    public void setVelocity(double velocityRps) {
        targetVelocityRps = Math.max(0.0, velocityRps);
    }
}
