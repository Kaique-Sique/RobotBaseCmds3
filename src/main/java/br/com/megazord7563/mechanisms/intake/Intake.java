/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.intake;

import br.com.megazord7563.ReblitzMechanism3d;
import br.com.megazord7563.constants.IntakeConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Intake mechanism with a dual-roller stage and an articulated pivot arm.
 *
 * <p>
 * Behavior is modeled as a Commands v3 {@link StateMachine}. Other code
 * requests a {@link
 * WantedState}; the machine runs the matching {@link SystemState}. The machine
 * always starts in
 * {@link SystemState#HOMING}, and the other states are only reachable once
 * homing has completed.
 */
public class Intake implements MechanismModel {
    /** States that other subsystems and commands can request. */
    public enum WantedState {
        /** Retract the pivot and hold the rollers at a low speed. */
        STOW,
        /**
         * Extend the pivot and keep the rollers stopped. Requested when the robot is
         * enabled.
         */
        DEPLOY,
        /** Deploy the pivot and run the rollers inward. */
        INTAKE,
        /** Deploy the pivot and run the rollers outward. */
        OUTTAKE,
        /** Stop all motors. */
        IDLE,
        /**
         * Re-run the homing routine; automatically becomes {@link #STOW} when finished.
         */
        HOME
    }

    /** States the mechanism is actually executing, logged for debugging. */
    public enum SystemState {
        HOMING,
        STOWING,
        DEPLOYING,
        INTAKING,
        OUTTAKING,
        IDLE
    }

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private final StateMachine stateMachine = new StateMachine("Intake");
    private static final Translation3d INTAKE_PIVOT = computeIntakePivot();

    /**
     * Largest distance the hopper has been pushed so far, in meters. It never moves
     * back.
     */
    private double hooperDisplacementMeters = 0.0;

    private WantedState wantedState = WantedState.STOW;
    private SystemState systemState = SystemState.HOMING;

    /**
     * Creates the intake and builds its state machine.
     *
     * @param io hardware abstraction for the pivot and rollers
     */
    public Intake(IntakeIO io) {
        this.io = io;

        // 1. Define every state first so that switchFromAny() covers all of them.
        var homing = addState(SystemState.HOMING, homingCommand());
        var stowing = addState(SystemState.STOWING, loopCommand("Intake Stowing", this::applyStow));
        var deploying = addState(SystemState.DEPLOYING, loopCommand("Intake Deploying", this::applyDeploy));
        var intaking = addState(SystemState.INTAKING, loopCommand("Intake Intaking", this::applyIntake));
        var outtaking = addState(SystemState.OUTTAKING, loopCommand("Intake Outtaking", this::applyOuttake));
        var idle = addState(SystemState.IDLE, loopCommand("Intake Idle", this::applyIdle));

        var operating = new StateMachine.State[] { stowing, deploying, intaking, outtaking, idle };

        // 2. Homing finishes on its own, then hands off to whichever state is wanted.
        homing.switchTo(stowing).whenCompleteAnd(() -> wantedState == WantedState.STOW);
        homing.switchTo(deploying).whenCompleteAnd(() -> wantedState == WantedState.DEPLOY);
        homing.switchTo(intaking).whenCompleteAnd(() -> wantedState == WantedState.INTAKE);
        homing.switchTo(outtaking).whenCompleteAnd(() -> wantedState == WantedState.OUTTAKE);
        homing.switchTo(idle).whenCompleteAnd(() -> wantedState == WantedState.IDLE);

        // 3. Once homed, any operating state can go to any other (or re-home).
        bind(homing, WantedState.HOME, operating);
        bind(stowing, WantedState.STOW, operating);
        bind(deploying, WantedState.DEPLOY, operating);
        bind(intaking, WantedState.INTAKE, operating);
        bind(outtaking, WantedState.OUTTAKE, operating);
        bind(idle, WantedState.IDLE, operating);

        stateMachine.setInitialState(homing);
    }

    /**
     * Adds a transition to {@code target} from every operating state except itself,
     * taken when
     * {@code wanted} is requested. The homing state is never a source, so a request
     * made while
     * homing waits for it to finish.
     */
    private void bind(StateMachine.State target, WantedState wanted, StateMachine.State[] operating) {
        var sources = Arrays.stream(operating)
                .filter(state -> state != target)
                .toArray(StateMachine.State[]::new);
        stateMachine.switchFromAny(sources).to(target).when(() -> wantedState == wanted);
    }

    /** Updates IO inputs and logs telemetry. */
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        Logger.recordOutput("Intake/WantedState", wantedState);
        Logger.recordOutput("Intake/SystemState", systemState);

        ReblitzMechanism3d.getInstance().setIntakePose3d(calculateIntakePose(getPivotPositionRad()));
        ReblitzMechanism3d.getInstance().setHooperPose3d(calculateHooperPose(getPivotPositionRad()));
    }

    /** Extends the intake as soon as the robot is enabled for the match. */
    @Override
    public void onEnable() {
        setWantedState(WantedState.DEPLOY);
    }

    /** Solves {@code offset = P - R(angle) * P} for the pivot point {@code P}. */
    private static Translation3d computeIntakePivot() {
        double angle = IntakeConstants.INTAKE_ROTATION_SIGN * IntakeConstants.INTAKE_REFERENCE_ANGLE_RAD;
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double ty = IntakeConstants.INTAKE_REFERENCE_OFFSET_Y_METERS;
        double tz = IntakeConstants.INTAKE_REFERENCE_OFFSET_Z_METERS;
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
    private Pose3d calculateIntakePose(double angleRad) {
        double clampedRad = Math.clamp(
                angleRad,
                IntakeConstants.PIVOT_MIN_ANGLE_RAD,
                IntakeConstants.PIVOT_MAX_ANGLE_RAD);

        Rotation3d rotation = new Rotation3d(IntakeConstants.INTAKE_ROTATION_SIGN * clampedRad, 0.0, 0.0);
        return new Pose3d(INTAKE_PIVOT.minus(INTAKE_PIVOT.rotateBy(rotation)), rotation);
    }

    /**
     * Calculates the hopper pose. The hopper is pushed by the intake, so its
     * displacement is read
     * from a measured angle-to-displacement table instead of a formula. Once
     * pushed, it stays there.
     *
     * @param angleRad current pivot angle in radians
     * @return updated hopper pose
     */
    private Pose3d calculateHooperPose(double angleRad) {
        hooperDisplacementMeters = Math.max(hooperDisplacementMeters, interpolateHooperDisplacement(angleRad));

        return new Pose3d(new Translation3d(0.0, -hooperDisplacementMeters, 0.0), Pose3d.ZERO.getRotation());
    }

    /**
     * Linearly interpolates the measured hopper displacement for {@code angleRad},
     * clamped to the
     * first and last table entries.
     */
    private static double interpolateHooperDisplacement(double angleRad) {
        double[] angles = IntakeConstants.HOOPER_TABLE_ANGLE_RAD;
        double[] displacements = IntakeConstants.HOOPER_TABLE_DISPLACEMENT_METERS;
        int last = angles.length - 1;

        if (angleRad <= angles[0]) {
            return displacements[0];
        }
        if (angleRad >= angles[last]) {
            return displacements[last];
        }

        for (int i = 1; i <= last; i++) {
            if (angleRad <= angles[i]) {
                double t = (angleRad - angles[i - 1]) / (angles[i] - angles[i - 1]);
                return displacements[i - 1] + t * (displacements[i] - displacements[i - 1]);
            }
        }
        return displacements[last];
    }

    // ------------------------------------------------------------------
    // State machine helpers
    // ------------------------------------------------------------------

    /**
     * Adds a state to the machine and records {@code state} as the active
     * {@link SystemState} on entry.
     */
    private StateMachine.State addState(SystemState state, Command command) {
        var s = stateMachine.addState(command);
        s.onEnter(() -> systemState = state);
        return s;
    }

    /**
     * Builds a command that runs {@code action} every loop until the state machine
     * cancels it.
     */
    private Command loopCommand(String name, Runnable action) {
        return run(coroutine -> {
            while (true) {
                action.run();
                coroutine.yield();
            }
        })
                .named(name);
    }

    /**
     * Builds the homing command: ramps the pivot position setpoint slowly toward
     * the hard stop using
     * the motor's closed-loop position control, waits until the arm stalls, then
     * zeroes the
     * encoder. The command finishes by itself, which triggers the transition out of
     * {@link
     * SystemState#HOMING}.
     */
    private Command homingCommand() {
        return run(coroutine -> {
            long start = Logger.getTimestamp();
            long last = start;
            long stalledSince = start;
            double setpointRad = inputs.pivotPositionRad;

            io.setCoastControl();

            while (true) {
                io.setPivotPosition(setpointRad);
                coroutine.yield();

                long now = Logger.getTimestamp();
                setpointRad += IntakeConstants.PIVOT_HOMING_RAMP_RAD_PER_SEC * (now - last) * 1e-6;
                last = now;

                boolean spinningUp = now - start < IntakeConstants.PIVOT_HOMING_SPINUP_TIME_SEC * 1e6;
                boolean moving = Math.abs(
                        inputs.pivotVelocityRadPerSec) >= IntakeConstants.PIVOT_HOMING_VELOCITY_THRESHOLD_RAD_PER_SEC;
                if (spinningUp || moving) {
                    stalledSince = now;
                } else if (now - stalledSince >= IntakeConstants.PIVOT_HOMING_SETTLE_TIME_SEC * 1e6) {
                    break;
                }
            }

            io.setBrakeControl();
            io.resetPivotPosition(IntakeConstants.PIVOT_HOMED_RAD);
            io.setPivotPosition(IntakeConstants.PIVOT_HOMED_RAD);
            if (wantedState == WantedState.HOME) {
                wantedState = WantedState.STOW;
            }
        })
                .named("Intake Homing");
    }

    // ------------------------------------------------------------------
    // State actions
    // ------------------------------------------------------------------

    /** Retracts the pivot and holds the rollers. */
    private void applyStow() {
        io.setPivotPosition(IntakeConstants.PIVOT_STOWED_RAD);
        io.setRollersVelocity(IntakeConstants.ROLLERS_HOLD_RAD_PER_SEC);
    }

    /** Extends the pivot and keeps the rollers stopped. */
    private void applyDeploy() {
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
        io.setRollersOpenLoop(0.0);
    }

    /** Deploys the pivot and pulls game pieces in. */
    private void applyIntake() {
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
        io.setRollersVelocity(IntakeConstants.ROLLERS_INTAKE_RAD_PER_SEC);
    }

    /** Deploys the pivot and pushes game pieces out. */
    private void applyOuttake() {
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
        io.setRollersVelocity(IntakeConstants.ROLLERS_OUTTAKE_RAD_PER_SEC);
    }

    /** Stops the pivot and rollers. */
    private void applyIdle() {
        io.setPivotOpenLoop(0.0);
        io.setRollersOpenLoop(0.0);
    }

    // ------------------------------------------------------------------
    // Public API
    // ------------------------------------------------------------------

    /**
     * Returns the state machine command. Schedule it once (for example at robot
     * init); it has no
     * requirements of its own, so it cannot be used as a default command.
     */
    public Command getStateMachine() {
        return stateMachine;
    }

    /**
     * Requests a new {@link WantedState}. Takes effect on the next scheduler loop.
     */
    public void setWantedState(WantedState wantedState) {
        this.wantedState = wantedState;
    }

    /** Returns the most recently requested {@link WantedState}. */
    public WantedState getWantedState() {
        return wantedState;
    }

    /** Returns the {@link SystemState} the mechanism is currently executing. */
    public SystemState getSystemState() {
        return systemState;
    }

    /**
     * Returns {@code true} once the pivot has been zeroed (i.e. the intake is not
     * homing).
     */
    public boolean isHomed() {
        return systemState != SystemState.HOMING;
    }

    /** Returns the latest measured pivot angle in radians. */
    public double getPivotPositionRad() {
        return inputs.pivotPositionRad;
    }

    /**
     * Returns {@code true} if the pivot is within tolerance of {@code targetRad}.
     */
    public boolean isPivotAtGoal(double targetRad) {
        return Math.abs(inputs.pivotPositionRad - targetRad) <= IntakeConstants.PIVOT_TOLERANCE_RAD;
    }

    /** Returns {@code true} if the pivot has reached the stowed position. */
    public boolean isStowed() {
        return isPivotAtGoal(IntakeConstants.PIVOT_STOWED_RAD);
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