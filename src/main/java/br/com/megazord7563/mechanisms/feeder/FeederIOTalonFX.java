/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.feeder;

import br.com.megazord7563.constants.FeederConstants;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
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

/** Phoenix 6 hardware implementation of {@link FeederIO} for three Kraken X60 motors. */
public class FeederIOTalonFX implements FeederIO {

    private final TalonFX leader;
    private final TalonFX followerOne;
    private final TalonFX followerTwo;

    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    private final MotorSignals leaderSignals;
    private final MotorSignals followerOneSignals;
    private final MotorSignals followerTwoSignals;

    /** Groups the telemetry signals associated with one TalonFX. */
    private record MotorSignals(
            TalonFX motor,
            StatusSignal<Angle> position,
            StatusSignal<AngularVelocity> velocity,
            StatusSignal<Voltage> appliedVolts,
            StatusSignal<Current> current) {}

    /** Creates and configures the leader and its two same-direction followers. */
    public FeederIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Feedback.SensorToMechanismRatio = FeederConstants.GEAR_RATIO;
        config.CurrentLimits.SupplyCurrentLimit = FeederConstants.SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        leader = TalonFXFactory.createDefaultTalon(FeederConstants.LEADER_ID);
        followerOne = TalonFXFactory.createPermanentFollowerTalon(
                FeederConstants.FOLLOWER_ONE_ID, leader, MotorAlignmentValue.Aligned);
        followerTwo = TalonFXFactory.createPermanentFollowerTalon(
                FeederConstants.FOLLOWER_TWO_ID, leader, MotorAlignmentValue.Aligned);

        Phoenix6Util.checkErrorAndRetry(() -> leader.getConfigurator().apply(config));
        Phoenix6Util.checkErrorAndRetry(() -> followerOne.getConfigurator().apply(config));
        Phoenix6Util.checkErrorAndRetry(() -> followerTwo.getConfigurator().apply(config));

        leaderSignals = createSignals(leader);
        followerOneSignals = createSignals(followerOne);
        followerTwoSignals = createSignals(followerTwo);

        Phoenix6Util.checkErrorAndRetry(
                () -> BaseStatusSignal.setUpdateFrequencyForAll(
                        50.0,
                        leaderSignals.position(),
                        leaderSignals.velocity(),
                        leaderSignals.appliedVolts(),
                        leaderSignals.current(),
                        followerOneSignals.position(),
                        followerOneSignals.velocity(),
                        followerOneSignals.appliedVolts(),
                        followerOneSignals.current(),
                        followerTwoSignals.position(),
                        followerTwoSignals.velocity(),
                        followerTwoSignals.appliedVolts(),
                        followerTwoSignals.current()));

        Phoenix6Util.checkErrorAndRetry(() -> leader.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> followerOne.optimizeBusUtilization());
        Phoenix6Util.checkErrorAndRetry(() -> followerTwo.optimizeBusUtilization());
    }

    private static MotorSignals createSignals(TalonFX motor) {
        return new MotorSignals(
                motor,
                motor.getPosition(),
                motor.getVelocity(),
                motor.getMotorVoltage(),
                motor.getSupplyCurrent());
    }

    /** Refreshes all CAN signals and copies motor telemetry into {@code inputs}. */
    @Override
    public void updateInputs(FeederIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                leaderSignals.position(),
                leaderSignals.velocity(),
                leaderSignals.appliedVolts(),
                leaderSignals.current(),
                followerOneSignals.position(),
                followerOneSignals.velocity(),
                followerOneSignals.appliedVolts(),
                followerOneSignals.current(),
                followerTwoSignals.position(),
                followerTwoSignals.velocity(),
                followerTwoSignals.appliedVolts(),
                followerTwoSignals.current());

        inputs.leaderConnected = leader.isConnected();
        inputs.leaderPositionRad = Units.rotationsToRadians(leaderSignals.position().getValueAsDouble());
        inputs.leaderVelocityRadPerSec =
                Units.rotationsToRadians(leaderSignals.velocity().getValueAsDouble());
        inputs.leaderAppliedVolts = leaderSignals.appliedVolts().getValueAsDouble();
        inputs.leaderCurrentAmps = leaderSignals.current().getValueAsDouble();

        inputs.followerOneConnected = followerOne.isConnected();
        inputs.followerOnePositionRad =
                Units.rotationsToRadians(followerOneSignals.position().getValueAsDouble());
        inputs.followerOneVelocityRadPerSec =
                Units.rotationsToRadians(followerOneSignals.velocity().getValueAsDouble());
        inputs.followerOneAppliedVolts = followerOneSignals.appliedVolts().getValueAsDouble();
        inputs.followerOneCurrentAmps = followerOneSignals.current().getValueAsDouble();

        inputs.followerTwoConnected = followerTwo.isConnected();
        inputs.followerTwoPositionRad =
                Units.rotationsToRadians(followerTwoSignals.position().getValueAsDouble());
        inputs.followerTwoVelocityRadPerSec =
                Units.rotationsToRadians(followerTwoSignals.velocity().getValueAsDouble());
        inputs.followerTwoAppliedVolts = followerTwoSignals.appliedVolts().getValueAsDouble();
        inputs.followerTwoCurrentAmps = followerTwoSignals.current().getValueAsDouble();
    }

    /** Applies voltage control to the leader; both followers mirror its output. */
    @Override
    public void setOutput(double output) {
        double volts = Math.clamp(output, -1.0, 1.0) * 12.0;
        Phoenix6Util.checkErrorAndRetry(() -> leader.setControl(voltageRequest.withOutput(volts)));
    }
}
