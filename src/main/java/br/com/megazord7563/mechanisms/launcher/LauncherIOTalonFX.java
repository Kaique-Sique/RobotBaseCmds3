/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.launcher;

import br.com.megazord7563.constants.LauncherConstants;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.team254.lib.drivers.Phoenix6Util;
import com.team254.lib.drivers.TalonFXFactory;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/** Phoenix 6 hardware implementation of {@link LauncherIO} for four Kraken X60 motors. */
public class LauncherIOTalonFX implements LauncherIO {

    private final TalonFX leader;
    private final TalonFX alignedFollower;
    private final TalonFX opposedFollowerOne;
    private final TalonFX opposedFollowerTwo;

    private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0);

    private final MotorSignals leaderSignals;
    private final MotorSignals alignedFollowerSignals;
    private final MotorSignals opposedFollowerOneSignals;
    private final MotorSignals opposedFollowerTwoSignals;

    /** Groups the telemetry signals associated with one TalonFX. */
    private record MotorSignals(
            StatusSignal<Angle> position,
            StatusSignal<AngularVelocity> velocity,
            StatusSignal<Voltage> appliedVolts,
            StatusSignal<Current> current) {}

    /** Creates and configures the flywheel leader and its aligned and opposed followers. */
    public LauncherIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Feedback.SensorToMechanismRatio = LauncherConstants.GEAR_RATIO;
        config.CurrentLimits.SupplyCurrentLimit = LauncherConstants.SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.Slot0.kP = LauncherConstants.VELOCITY_KP;
        config.Slot0.kI = LauncherConstants.VELOCITY_KI;
        config.Slot0.kD = LauncherConstants.VELOCITY_KD;
        config.Slot0.kV = LauncherConstants.VELOCITY_KV;

        leader = TalonFXFactory.createDefaultTalon(LauncherConstants.LEADER_ID);
        alignedFollower = TalonFXFactory.createPermanentFollowerTalon(
                LauncherConstants.ALIGNED_FOLLOWER_ID, leader, MotorAlignmentValue.Aligned);
        opposedFollowerOne = TalonFXFactory.createPermanentFollowerTalon(
                LauncherConstants.OPPOSED_FOLLOWER_ONE_ID, leader, MotorAlignmentValue.Opposed);
        opposedFollowerTwo = TalonFXFactory.createPermanentFollowerTalon(
                LauncherConstants.OPPOSED_FOLLOWER_TWO_ID, leader, MotorAlignmentValue.Opposed);

        Phoenix6Util.checkErrorAndRetry(() -> leader.getConfigurator().apply(config));
        Phoenix6Util.checkErrorAndRetry(() -> alignedFollower.getConfigurator().apply(config));
        Phoenix6Util.checkErrorAndRetry(() -> opposedFollowerOne.getConfigurator().apply(config));
        Phoenix6Util.checkErrorAndRetry(() -> opposedFollowerTwo.getConfigurator().apply(config));

        leaderSignals = createSignals(leader);
        alignedFollowerSignals = createSignals(alignedFollower);
        opposedFollowerOneSignals = createSignals(opposedFollowerOne);
        opposedFollowerTwoSignals = createSignals(opposedFollowerTwo);

        Phoenix6Util.checkErrorAndRetry(
                () -> BaseStatusSignal.setUpdateFrequencyForAll(
                        50.0,
                        leaderSignals.position(),
                        leaderSignals.velocity(),
                        leaderSignals.appliedVolts(),
                        leaderSignals.current(),
                        alignedFollowerSignals.position(),
                        alignedFollowerSignals.velocity(),
                        alignedFollowerSignals.appliedVolts(),
                        alignedFollowerSignals.current(),
                        opposedFollowerOneSignals.position(),
                        opposedFollowerOneSignals.velocity(),
                        opposedFollowerOneSignals.appliedVolts(),
                        opposedFollowerOneSignals.current(),
                        opposedFollowerTwoSignals.position(),
                        opposedFollowerTwoSignals.velocity(),
                        opposedFollowerTwoSignals.appliedVolts(),
                        opposedFollowerTwoSignals.current()));

        Phoenix6Util.checkErrorAndRetry(() -> leader.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> alignedFollower.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> opposedFollowerOne.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> opposedFollowerTwo.optimizeBusUtilization());
    }

    private static MotorSignals createSignals(TalonFX motor) {
        return new MotorSignals(
                motor.getPosition(),
                motor.getVelocity(),
                motor.getMotorVoltage(),
                motor.getSupplyCurrent());
    }

    /** Refreshes all CAN signals and copies motor telemetry into {@code inputs}. */
    @Override
    public void updateInputs(LauncherIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                leaderSignals.position(),
                leaderSignals.velocity(),
                leaderSignals.appliedVolts(),
                leaderSignals.current(),
                alignedFollowerSignals.position(),
                alignedFollowerSignals.velocity(),
                alignedFollowerSignals.appliedVolts(),
                alignedFollowerSignals.current(),
                opposedFollowerOneSignals.position(),
                opposedFollowerOneSignals.velocity(),
                opposedFollowerOneSignals.appliedVolts(),
                opposedFollowerOneSignals.current(),
                opposedFollowerTwoSignals.position(),
                opposedFollowerTwoSignals.velocity(),
                opposedFollowerTwoSignals.appliedVolts(),
                opposedFollowerTwoSignals.current());

        inputs.leaderConnected = leader.isConnected();
        inputs.leaderPositionRot = leaderSignals.position().getValueAsDouble();
        inputs.leaderVelocityRps = leaderSignals.velocity().getValueAsDouble();
        inputs.leaderAppliedVolts = leaderSignals.appliedVolts().getValueAsDouble();
        inputs.leaderCurrentAmps = leaderSignals.current().getValueAsDouble();

        inputs.alignedFollowerConnected = alignedFollower.isConnected();
        inputs.alignedFollowerPositionRot = alignedFollowerSignals.position().getValueAsDouble();
        inputs.alignedFollowerVelocityRps = alignedFollowerSignals.velocity().getValueAsDouble();
        inputs.alignedFollowerAppliedVolts = alignedFollowerSignals.appliedVolts().getValueAsDouble();
        inputs.alignedFollowerCurrentAmps = alignedFollowerSignals.current().getValueAsDouble();

        inputs.opposedFollowerOneConnected = opposedFollowerOne.isConnected();
        inputs.opposedFollowerOnePositionRot =
                -opposedFollowerOneSignals.position().getValueAsDouble();
        inputs.opposedFollowerOneVelocityRps =
                -opposedFollowerOneSignals.velocity().getValueAsDouble();
        inputs.opposedFollowerOneAppliedVolts =
                opposedFollowerOneSignals.appliedVolts().getValueAsDouble();
        inputs.opposedFollowerOneCurrentAmps = opposedFollowerOneSignals.current().getValueAsDouble();

        inputs.opposedFollowerTwoConnected = opposedFollowerTwo.isConnected();
        inputs.opposedFollowerTwoPositionRot =
                -opposedFollowerTwoSignals.position().getValueAsDouble();
        inputs.opposedFollowerTwoVelocityRps =
                -opposedFollowerTwoSignals.velocity().getValueAsDouble();
        inputs.opposedFollowerTwoAppliedVolts =
                opposedFollowerTwoSignals.appliedVolts().getValueAsDouble();
        inputs.opposedFollowerTwoCurrentAmps = opposedFollowerTwoSignals.current().getValueAsDouble();
    }

    /** Commands the flywheel leader to the requested velocity; all followers mirror its output. */
    @Override
    public void setVelocity(double velocityRps) {
        double targetVelocityRps = Math.max(0.0, velocityRps);
        Phoenix6Util.checkErrorAndRetry(
                () -> leader.setControl(velocityRequest.withVelocity(targetVelocityRps)));
    }
}
