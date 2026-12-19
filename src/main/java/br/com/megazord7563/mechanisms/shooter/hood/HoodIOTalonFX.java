/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.shooter.hood;

import br.com.megazord7563.constants.HoodConstants;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.team254.lib.drivers.Phoenix6Util;
import com.team254.lib.drivers.TalonFXFactory;
import static com.team254.lib.drivers.TalonUtil.*;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/** Phoenix 6 hardware implementation of {@link HoodIO} for a single Kraken X44. */
public class HoodIOTalonFX implements HoodIO {
    private final TalonFX hoodMotor;

    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final PositionVoltage positionRequest = new PositionVoltage(0.0);
    private final NeutralOut brakeOutRequest = new NeutralOut();
    private final CoastOut coastOutRequest = new CoastOut();

    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> volts;
    private final StatusSignal<Current> current;

    /** Creates and configures the hood TalonFX controller. */
    public HoodIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Feedback.SensorToMechanismRatio = HoodConstants.HOOD_GEAR_RATIO;
        config.CurrentLimits.SupplyCurrentLimit = HoodConstants.HOOD_SUPPLY_CURRENT_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        // The Talon works in volts per rotation, the constants are in volts per radian.
        config.Slot0.kP = Units.rotationsToRadians(HoodConstants.HOOD_KP);
        config.Slot0.kI = Units.rotationsToRadians(HoodConstants.HOOD_KI);
        config.Slot0.kD = Units.rotationsToRadians(HoodConstants.HOOD_KD);

        // Hardware travel limits (the encoder reads 0 at the hard stop on boot).
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
                Units.radiansToRotations(HoodConstants.HOOD_MIN_ANGLE_RAD);
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
                Units.radiansToRotations(HoodConstants.HOOD_MAX_ANGLE_RAD);
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        this.hoodMotor = TalonFXFactory.createDefaultTalon(HoodConstants.HOOD_ID);

        checkStickyFaults("hood", hoodMotor);
        applyAndCheckConfiguration(hoodMotor, config);

        position = hoodMotor.getPosition();
        velocity = hoodMotor.getVelocity();
        volts = hoodMotor.getMotorVoltage();
        current = hoodMotor.getSupplyCurrent();

        Phoenix6Util.checkErrorAndRetry(
                () -> BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, velocity, volts, current));
        Phoenix6Util.checkErrorAndRetry(() -> hoodMotor.optimizeBusUtilization());
    }

    /** Refreshes CAN signals and copies the latest telemetry into {@code inputs}. */
    @Override
    public void updateInputs(HoodIOInputs inputs) {
        var status = BaseStatusSignal.refreshAll(position, velocity, volts, current);

        inputs.connected = status.isOK() && hoodMotor.isConnected();
        inputs.positionRad = Units.rotationsToRadians(position.getValueAsDouble());
        inputs.velocityRadPerSec = Units.rotationsToRadians(velocity.getValueAsDouble());
        inputs.appliedVolts = volts.getValueAsDouble();
        inputs.currentAmps = current.getValueAsDouble();
    }

    /** Commands open-loop voltage output on the hood motor. */
    @Override
    public void setOpenLoop(double output) {
        Phoenix6Util.checkErrorAndRetry(
                () -> hoodMotor.setControl(
                        voltageRequest.withOutput(Math.clamp(output, -1.0, 1.0) * 12.0)));
    }

    /** Commands the hood motor to a target mechanism angle in radians. */
    @Override
    public void setPosition(double positionRad) {
        Phoenix6Util.checkErrorAndRetry(
                () -> hoodMotor.setControl(
                        positionRequest.withPosition(Units.radiansToRotations(positionRad))));
    }

    /** Overwrites the hood encoder so the current physical position reads {@code positionRad}. */
    @Override
    public void resetPosition(double positionRad) {
        Phoenix6Util.checkErrorAndRetry(
                () -> hoodMotor.setPosition(Units.radiansToRotations(positionRad)));
    }

    /** Sets brake neutral mode on the hood motor. */
    @Override
    public void setBrakeControl() {
        Phoenix6Util.checkErrorAndRetry(() -> hoodMotor.setControl(brakeOutRequest));
    }

    /** Sets coast neutral mode on the hood motor. */
    @Override
    public void setCoastControl() {
        Phoenix6Util.checkErrorAndRetry(() -> hoodMotor.setControl(coastOutRequest));
    }
}