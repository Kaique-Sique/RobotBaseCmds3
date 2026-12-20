/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import java.util.ArrayList;
import java.util.List;


import br.com.megazord7563.constants.RobotConstants;
import br.com.megazord7563.constants.RobotConstants.Mode;
import br.com.megazord7563.constants.TunerConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import br.com.megazord7563.lib.framework.RobotDSModes;
import br.com.megazord7563.lib.framework.RobotDSModes.DSMode;
import br.com.megazord7563.mechanisms.drive.Drive;
import br.com.megazord7563.mechanisms.drive.GyroIO;
import br.com.megazord7563.mechanisms.drive.GyroIOPigeon2;
import br.com.megazord7563.mechanisms.drive.ModuleIO;
import br.com.megazord7563.mechanisms.drive.ModuleIOSim;
import br.com.megazord7563.mechanisms.drive.ModuleIOTalonFX;
import br.com.megazord7563.mechanisms.intake.Intake;
import br.com.megazord7563.mechanisms.intake.IntakeIO;
import br.com.megazord7563.mechanisms.intake.IntakeIOSim;
import br.com.megazord7563.mechanisms.intake.IntakeIOTalonFX;
import br.com.megazord7563.mechanisms.feeder.Feeder;
import br.com.megazord7563.mechanisms.feeder.FeederIO;
import br.com.megazord7563.mechanisms.feeder.FeederIOSim;
import br.com.megazord7563.mechanisms.feeder.FeederIOTalonFX;
import br.com.megazord7563.mechanisms.launcher.Launcher;
import br.com.megazord7563.mechanisms.launcher.LauncherIO;
import br.com.megazord7563.mechanisms.launcher.LauncherIOSim;
import br.com.megazord7563.mechanisms.launcher.LauncherIOTalonFX;
import br.com.megazord7563.mechanisms.shooter.hood.Hood;
import br.com.megazord7563.mechanisms.shooter.hood.HoodIO;
import br.com.megazord7563.mechanisms.shooter.hood.HoodIOSim;
import br.com.megazord7563.mechanisms.shooter.hood.HoodIOTalonFX;

/**
 * Container responsible for constructing, registering and managing robot mechanisms.
 *
 * <p>Each mechanism is built by a private factory method in this class ({@code createDrive}, for
 * example), which selects the IO implementations for the configured robot mode: real hardware,
 * simulation or log replay. To add a mechanism, write its factory here and pass the result to
 * {@link #register(MechanismModel)}.
 *
 * <p>Use {@link #getInstance()} to access the shared instance. It must first be obtained in the
 * {@code Robot} constructor (see {@code Robot#systems}), because the periodic callback is bound to
 * the scope that is active when it is registered.
 */
public final class Systems {

    /** Swerve drive mechanism. */
    private final Drive drive;

    /** Intake mechanism. */
    private final Intake intake;

    /** Hood mechanism. */
    private final Hood hood;

    /** Feeder mechanism. */
    private final Feeder feeder;

    /** Launcher flywheel mechanism. */
    private final Launcher launcher;

    /** Registered robot mechanisms. */
    private final ArrayList<MechanismModel> mechanisms = new ArrayList<>();

    /** Whether the robot is running in simulation. */
    private final boolean simulation;

    /** Previous Driver Station mode. */
    private DSMode lastMode = DSMode.DISABLED;

    /** Shared Systems instance. */
    private static Systems instance;

    /**
     * Returns the shared Systems instance.
     *
     * @return the Systems instance
     */
    public static Systems getInstance() {
        if (instance == null) {
            instance = new Systems(RobotConstants.CURRENT_MODE);
        }

        return instance;
    }

    /**
     * Constructs all robot mechanisms.
     *
     * @param currentMode the configured robot execution mode
     */
    private Systems(Mode currentMode) {

        simulation = currentMode == Mode.SIM;

        drive = register(createDrive(currentMode));
        intake = register(createIntake(currentMode));
        hood = register(createHood(currentMode));
        feeder = register(createFeeder(currentMode));
        launcher = register(createLauncher(currentMode));

        // run() is NOT registered with the Scheduler here: a periodic callback is bound to the
        // robot mode/opmode scope active at construction and is silently removed when that scope
        // ends. Robot.robotPeriodic() calls run() directly instead. Mechanism state machines are
        // scheduled by their periodic() methods while the robot is enabled.
    }

    /**
     * Creates an instance with only the given mechanisms, without hardware or scheduler
     * registration. Used by unit tests; {@link #getDrive()}, {@link #getIntake()} and {@link #getHood()} return
     * {@code null}.
     *
     * @param simulation whether to run simulation callbacks
     * @param testMechanisms mechanisms to register
     */
    Systems(boolean simulation, MechanismModel... testMechanisms) {
        this.simulation = simulation;
        this.drive = null;
        this.intake = null;
        this.hood = null;
        this.feeder = null;
        this.launcher = null;
        mechanisms.addAll(List.of(testMechanisms));
    }

    /**
     * Creates the swerve drive with the IO implementations that match the robot mode.
     *
     * @param mode robot mode: real hardware, physics simulation or log replay
     * @return the new drive
     */
    private static Drive createDrive(Mode mode) {
        return switch (mode) {
            // Real robot: hardware IO implementations.
            case REAL -> new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

            // Simulation: simulated IO implementations.
            case SIM -> new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));

            // Log replay: empty IO implementations.
            case REPLAY -> new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        };
    }

    /**
     * Creates the intake with the IO implementation that matches the robot mode.
     *
     * @param mode robot mode: real hardware, physics simulation or log replay
     * @return the new intake
     */
    private static Intake createIntake(Mode mode) {
        return switch (mode) {
            // Real robot: Kraken X60 hardware IO.
            case REAL -> new Intake(new IntakeIOTalonFX());

            // Simulation: physics-based IO.
            case SIM -> new Intake(new IntakeIOSim());

            // Log replay: empty IO implementation.
            case REPLAY -> new Intake(new IntakeIO() {});
        };
    }

    /**
     * Creates the feeder with the IO implementation that matches the robot mode.
     *
     * @param mode robot mode: real hardware, physics simulation or log replay
     * @return the new feeder
     */
    private static Feeder createFeeder(Mode mode) {
        return switch (mode) {
            // Real robot: three Kraken X60 motors.
            case REAL -> new Feeder(new FeederIOTalonFX());

            // Simulation: physics-based roller simulation.
            case SIM -> new Feeder(new FeederIOSim());

            // Log replay: empty IO implementation.
            case REPLAY -> new Feeder(new FeederIO() {});
        };
    }

    /**
     * Creates the launcher with the IO implementation that matches the robot mode.
     *
     * @param mode robot mode: real hardware, physics simulation or log replay
     * @return the new launcher
     */
    private static Launcher createLauncher(Mode mode) {
        return switch (mode) {
            // Real robot: four Kraken X60 flywheel motors.
            case REAL -> new Launcher(new LauncherIOTalonFX());

            // Simulation: physics-based flywheel simulation with velocity PID.
            case SIM -> new Launcher(new LauncherIOSim());

            // Log replay: empty IO implementation.
            case REPLAY -> new Launcher(new LauncherIO() {});
        };
    }

    /**
     * Creates the hood with the IO implementation that matches the robot mode.
     *
     * @param mode robot mode: real hardware, physics simulation or log replay
     * @return the new hood
     */
    private static Hood createHood(Mode mode) {
        return switch (mode) {
            // Real robot: Kraken X44 hardware IO.
            case REAL -> new Hood(new HoodIOTalonFX());

            // Simulation: physics-based IO.
            case SIM -> new Hood(new HoodIOSim());

            // Log replay: empty IO implementation.
            case REPLAY -> new Hood(new HoodIO() {});
        };
    }

    /**
     * Registers a mechanism in the system.
     *
     * @param <T> the mechanism type
     * @param mechanism the mechanism to register
     * @return the same mechanism, so it can be assigned in one statement
     */
    public <T extends MechanismModel> T register(T mechanism) {
        mechanisms.add(mechanism);
        return mechanism;
    }

    /**
     * Returns the robot drive mechanism.
     *
     * @return the drive mechanism
     */
    public Drive getDrive() {
        return drive;
    }

    /**
     * Returns the robot intake mechanism.
     *
     * @return the intake mechanism
     */
    public Intake getIntake() {
        return intake;
    }

    /**
     * Returns the robot hood mechanism.
     *
     * @return the hood mechanism
     */
    public Hood getHood() {
        return hood;
    }

    /**
     * Returns the robot feeder mechanism.
     *
     * @return the feeder mechanism
     */
    public Feeder getFeeder() {
        return feeder;
    }

    /**
     * Returns the robot launcher mechanism.
     *
     * @return the launcher mechanism
     */
    public Launcher getLauncher() {
        return launcher;
    }

    /**
     * Returns the current Driver Station mode.
     *
     * @return the current operational mode
     */
    public DSMode getCurrentMode() {
        return lastMode;
    }

    /** Runs all registered mechanisms and handles mode transitions. */
    public void run() {
        run(RobotDSModes.getActiveMode());
    }

    /**
     * Runs one cycle for the given Driver Station mode.
     *
     * @param currentMode the mode to run in
     */
    void run(DSMode currentMode) {

        // Handle mode transitions before executing mechanism periodic methods.
        if (currentMode != lastMode) {
            handleModeTransition(lastMode, currentMode);
            lastMode = currentMode;
        }

        // Execute regular mechanism updates.
        mechanisms.forEach(MechanismModel::periodic);

        // Execute simulation-specific updates.
        if (simulation) {
            mechanisms.forEach(MechanismModel::simulationPeriodic);
        }
    }

    /**
     * Handles Driver Station mode transitions.
     *
     * @param previousMode the previous operational mode
     * @param currentMode the new operational mode
     */
    private void handleModeTransition(DSMode previousMode, DSMode currentMode) {

        if (!previousMode.isEnabled() && currentMode.isEnabled()) {

            // Robot transitions from disabled to enabled.
            mechanisms.forEach(MechanismModel::onEnable);

        } else if (previousMode.isEnabled() && !currentMode.isEnabled()) {

            // Robot transitions from enabled to disabled.
            mechanisms.forEach(MechanismModel::onDisable);

        } else if (previousMode.isEnabled() && currentMode.isEnabled()) {

            // Robot changes operational mode while remaining enabled.
            mechanisms.forEach(
                mechanism -> mechanism.onModeChange(previousMode, currentMode));
        }
    }
}