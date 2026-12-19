/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.intake;

import br.com.megazord7563.constants.IntakeConstants;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.team254.lib.drivers.Phoenix6Util;
import com.team254.lib.drivers.TalonFXFactory;
import static com.team254.lib.drivers.TalonUtil.*;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Phoenix 6 hardware implementation of {@link IntakeIO} for SystemCore using Team 254 driver
 * utilities and WPILib 2027 alpha-8 types.
 */
public class IntakeIOTalonFX implements IntakeIO {
    private final TalonFX rollersLeader;
    private final TalonFX rollersFollower;
    private final TalonFX pivotMotor;

    private final VoltageOut rollersVoltageRequest = new VoltageOut(0.0);
    private final VoltageOut pivotVoltageRequest = new VoltageOut(0.0);
    private final PositionVoltage pivotPositionRequest = new PositionVoltage(0.0);
    private final NeutralOut breakOutRequest = new NeutralOut();
    private final CoastOut coastOutRequest = new CoastOut();

    private final StatusSignal<Angle> leaderPos;
    private final StatusSignal<AngularVelocity> leaderVel;
    private final StatusSignal<Voltage> leaderVolts;
    private final StatusSignal<Current> leaderCurrent;

    private final StatusSignal<Angle> followerPos;
    private final StatusSignal<AngularVelocity> followerVel;
    private final StatusSignal<Voltage> followerVolts;
    private final StatusSignal<Current> followerCurrent;

    private final StatusSignal<Angle> pivotPos;
    private final StatusSignal<AngularVelocity> pivotVel;
    private final StatusSignal<Voltage> pivotVolts;
    private final StatusSignal<Current> pivotCurrent;

    /** Creates and configures the roller and pivot TalonFX controllers on SystemCore. */
    public IntakeIOTalonFX() {
        TalonFXConfiguration rollersConfig = new TalonFXConfiguration();
        rollersConfig.Feedback.SensorToMechanismRatio = IntakeConstants.ROLLERS_GEAR_RATIO;
        rollersConfig.CurrentLimits.SupplyCurrentLimit =
                IntakeConstants.ROLLERS_SUPPLY_CURRENT_LIMIT_AMPS;
        rollersConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        rollersConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        TalonFXConfiguration pivotConfig = new TalonFXConfiguration();
        pivotConfig.Feedback.SensorToMechanismRatio = IntakeConstants.PIVOT_GEAR_RATIO;
        pivotConfig.CurrentLimits.SupplyCurrentLimit =
                IntakeConstants.PIVOT_SUPPLY_CURRENT_LIMIT_AMPS;
        pivotConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        pivotConfig.Slot0.kP = IntakeConstants.PIVOT_KP;
        pivotConfig.Slot0.kI = IntakeConstants.PIVOT_KI;
        pivotConfig.Slot0.kD = IntakeConstants.PIVOT_KD;

        this.rollersLeader = TalonFXFactory.createDefaultTalon(IntakeConstants.ROLLERS_LEADER_ID);
        this.rollersFollower =
                TalonFXFactory.createPermanentFollowerTalon(
                        IntakeConstants.ROLLERS_FOLLOWER_ID,
                        rollersLeader,
                        MotorAlignmentValue.Opposed);
        this.pivotMotor = TalonFXFactory.createDefaultTalon(IntakeConstants.PIVOT_ID);


        checkStickyFaults("intake roller", rollersLeader);
        checkStickyFaults("intake pivot", pivotMotor);
        checkStickyFaults("intake follower", rollersFollower);
        applyAndCheckConfiguration(rollersLeader, rollersConfig);
        applyAndCheckConfiguration(rollersFollower, rollersConfig);
        applyAndCheckConfiguration(pivotMotor, pivotConfig);
        Phoenix6Util.checkErrorAndRetry(
                () ->
                        rollersFollower.setControl(
                                new Follower(
                                        IntakeConstants.ROLLERS_LEADER_ID.getDeviceNumber(),
                                        MotorAlignmentValue.Opposed)));

        leaderPos = rollersLeader.getPosition();
        leaderVel = rollersLeader.getVelocity();
        leaderVolts = rollersLeader.getMotorVoltage();
        leaderCurrent = rollersLeader.getSupplyCurrent();

        followerPos = rollersFollower.getPosition();
        followerVel = rollersFollower.getVelocity();
        followerVolts = rollersFollower.getMotorVoltage();
        followerCurrent = rollersFollower.getSupplyCurrent();

        pivotPos = pivotMotor.getPosition();
        pivotVel = pivotMotor.getVelocity();
        pivotVolts = pivotMotor.getMotorVoltage();
        pivotCurrent = pivotMotor.getSupplyCurrent();

        Phoenix6Util.checkErrorAndRetry(
                () ->
                        BaseStatusSignal.setUpdateFrequencyForAll(
                                50.0,
                                leaderPos, leaderVel, leaderVolts, leaderCurrent,
                                followerPos, followerVel, followerVolts, followerCurrent,
                                pivotPos, pivotVel, pivotVolts, pivotCurrent));
        Phoenix6Util.checkErrorAndRetry(() -> rollersLeader.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> rollersFollower.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> pivotMotor.optimizeBusUtilization());
    }

    /** Refreshes CAN signals and copies the latest telemetry into {@code inputs}. */
    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        var status =
                BaseStatusSignal.refreshAll(
                        leaderPos, leaderVel, leaderVolts, leaderCurrent,
                        followerPos, followerVel, followerVolts, followerCurrent,
                        pivotPos, pivotVel, pivotVolts, pivotCurrent);

        inputs.rollersLeaderConnected = status.isOK();
        inputs.rollersLeaderPositionRad = Units.rotationsToRadians(leaderPos.getValueAsDouble());
        inputs.rollersLeaderVelocityRadPerSec =
                Units.rotationsToRadians(leaderVel.getValueAsDouble());
        inputs.rollersLeaderAppliedVolts = leaderVolts.getValueAsDouble();
        inputs.rollersLeaderCurrentAmps = leaderCurrent.getValueAsDouble();

        inputs.rollersFollowerConnected = rollersFollower.isConnected();
        inputs.rollersFollowerPositionRad =
                Units.rotationsToRadians(followerPos.getValueAsDouble());
        inputs.rollersFollowerVelocityRadPerSec =
                Units.rotationsToRadians(followerVel.getValueAsDouble());
        inputs.rollersFollowerAppliedVolts = followerVolts.getValueAsDouble();
        inputs.rollersFollowerCurrentAmps = followerCurrent.getValueAsDouble();

        inputs.pivotConnected = pivotMotor.isConnected();
        inputs.pivotPositionRad = Units.rotationsToRadians(pivotPos.getValueAsDouble());
        inputs.pivotVelocityRadPerSec = Units.rotationsToRadians(pivotVel.getValueAsDouble());
        inputs.pivotAppliedVolts = pivotVolts.getValueAsDouble();
        inputs.pivotCurrentAmps = pivotCurrent.getValueAsDouble();
    }

    /** Commands open-loop voltage output on the roller leader. */
    @Override
    public void setRollersOpenLoop(double output) {
        Phoenix6Util.checkErrorAndRetry(
                () ->
                        rollersLeader.setControl(
                                rollersVoltageRequest.withOutput(
                                        Math.clamp(output, -1.0, 1.0) * 12.0)));
    }

    /** Commands open-loop voltage output on the pivot motor. */
    @Override
    public void setPivotOpenLoop(double output) {
        Phoenix6Util.checkErrorAndRetry(
                () ->
                        pivotMotor.setControl(
                                pivotVoltageRequest.withOutput(
                                        Math.clamp(output, -1.0, 1.0) * 12.0)));
    }

    /** Commands the roller leader toward the requested angular velocity using feedforward voltage. */
    @Override
    public void setRollersVelocity(double velocityRadPerSec) {
        double approxVolts =
                Math.clamp(velocityRadPerSec * IntakeConstants.ROLLERS_KV, -12.0, 12.0);
        Phoenix6Util.checkErrorAndRetry(
                () -> rollersLeader.setControl(rollersVoltageRequest.withOutput(approxVolts)));
    }

    /** Commands the pivot motor to a target mechanism angle in radians. */
    @Override
    public void setPivotPosition(Double positionRads) {
        if (positionRads == null) {
            setPivotOpenLoop(0.0);
            return;
        }
        Phoenix6Util.checkErrorAndRetry(
                () ->
                        pivotMotor.setControl(
                                pivotPositionRequest.withPosition(
                                        Units.radiansToRotations(positionRads))));
    }

        /** Overwrites the pivot encoder so the current physical position reads {@code positionRad}. */
    @Override
    public void resetPivotPosition(double positionRad) {
        Phoenix6Util.checkErrorAndRetry(
                () -> pivotMotor.setPosition(Units.radiansToRotations(positionRad)));
    }

    /** Sets brake neutral mode on all intake motors. */
    @Override
    public void setBrakeControl() {
        Phoenix6Util.checkErrorAndRetry(() -> rollersLeader.setControl(breakOutRequest));
        Phoenix6Util.checkErrorAndRetry(() -> rollersFollower.setControl(breakOutRequest));
        Phoenix6Util.checkErrorAndRetry(() -> pivotMotor.setControl(breakOutRequest));
    }

    /** Sets coast neutral mode on all intake motors. */
    @Override
    public void setCoastControl() {
        Phoenix6Util.checkErrorAndRetry(() -> rollersLeader.setControl(coastOutRequest));
        Phoenix6Util.checkErrorAndRetry(() -> rollersFollower.setControl(coastOutRequest));
        Phoenix6Util.checkErrorAndRetry(() -> pivotMotor.setControl(coastOutRequest));
    }
}