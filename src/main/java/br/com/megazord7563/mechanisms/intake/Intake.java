/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.intake;

import br.com.megazord7563.ReblitzMechanism3d;
import br.com.megazord7563.constants.IntakeConstants;
import br.com.megazord7563.lib.framework.MechanismModel;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.command3.StateMachine;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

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

    /**
     * Whether the pivot encoder has been zeroed. Survives disable/enable cycles.
     */
    private boolean homed = false;

    private WantedState wantedState = WantedState.STOW;
    private int transitionCount = 0;
    private SystemState systemState = SystemState.HOMING;

    /** Timestamp (microseconds) of the last state entry. */
    private long stateEnteredTimestamp = Logger.getTimestamp();

    /** Last neutral mode commanded, for logging. */
    private String neutralMode = "UNKNOWN";

    /** Last pivot position goal commanded, in radians. */
    private double pivotTargetRad = IntakeConstants.PIVOT_STOWED_RAD;

    /** Last rollers velocity goal commanded, in rad/s. */
    private double rollersTargetRadPerSec = 0.0;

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

        // 2. Homing finishes on its own, then hands off to whichever state is wanted.
        homing.switchTo(stowing).whenCompleteAnd(() -> wantedState == WantedState.STOW);
        homing.switchTo(deploying).whenCompleteAnd(() -> wantedState == WantedState.DEPLOY);
        homing.switchTo(intaking).whenCompleteAnd(() -> wantedState == WantedState.INTAKE);
        homing.switchTo(outtaking).whenCompleteAnd(() -> wantedState == WantedState.OUTTAKE);
        homing.switchTo(idle).whenCompleteAnd(() -> wantedState == WantedState.IDLE);

        bind(homing, WantedState.HOME, stowing, deploying, intaking, outtaking, idle);
        bind(stowing, WantedState.STOW, deploying, intaking, outtaking, idle, homing);
        bind(idle, WantedState.IDLE, stowing, deploying, intaking, outtaking, homing);
        bind(deploying, WantedState.DEPLOY, stowing, intaking, idle, outtaking, homing);
        bind(intaking, WantedState.INTAKE, stowing, deploying, idle, outtaking, homing);
        bind(outtaking, WantedState.OUTTAKE, stowing, deploying, idle, intaking, homing);

        stateMachine.setInitialState(homing);
    }

    /**
     * Permite a transição para {@code target} (quando {@code wanted} for pedido)
     * somente a partir dos estados em {@code sources}.
     */
    private void bind(StateMachine.State target, WantedState wanted, StateMachine.State... sources) {
        stateMachine.switchFromAny(sources).to(target).when(() -> wantedState == wanted);
    }

    /** Updates IO inputs and logs telemetry. */
    @Override
    public void periodic() {
        // The state commands require this mechanism, and mechanisms are not
        // controllable while
        // disabled, so the Scheduler cancels the whole state machine on every disable.
        // Schedule it
        // again whenever the robot is enabled (a no-op if it is already running).
        if (RobotState.isEnabled()) {
            Scheduler.getDefault().schedule(stateMachine);
        }

        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        // State
        Logger.recordOutput("Intake/WantedState", wantedState);
        Logger.recordOutput("Intake/SystemState", systemState);
        Logger.recordOutput("Intake/TimeInStateSec", (Logger.getTimestamp() - stateEnteredTimestamp) * 1e-6);
        Logger.recordOutput("Intake/Enabled", RobotState.isEnabled());
        Logger.recordOutput("Intake/Homed", homed);
        Logger.recordOutput("Intake/StateMachineRunning", Scheduler.getDefault().isRunning(stateMachine));
        Logger.recordOutput("Intake/NeutralMode", neutralMode);

        // Pivot targets and tracking
        double pivotRad = getPivotPositionRad();
        Logger.recordOutput("Intake/PivotPositionDeg", Units.radiansToDegrees(pivotRad));
        Logger.recordOutput("Intake/PivotTargetRad", pivotTargetRad);
        Logger.recordOutput("Intake/PivotTargetDeg", Units.radiansToDegrees(pivotTargetRad));
        Logger.recordOutput("Intake/PivotErrorRad", pivotRad - pivotTargetRad);
        Logger.recordOutput("Intake/PivotErrorDeg", Units.radiansToDegrees(pivotRad - pivotTargetRad));
        Logger.recordOutput("Intake/PivotAtGoal", isPivotAtGoal(pivotTargetRad));
        Logger.recordOutput("Intake/PivotAtStowed", isStowed());
        Logger.recordOutput("Intake/PivotAtDeployed", isPivotAtGoal(IntakeConstants.PIVOT_DEPLOYED_RAD));
        Logger.recordOutput("Intake/PivotStowedErrorRad", pivotRad - IntakeConstants.PIVOT_STOWED_RAD);
        Logger.recordOutput("Intake/PivotDeployedErrorRad", pivotRad - IntakeConstants.PIVOT_DEPLOYED_RAD);

        // Rollers target
        Logger.recordOutput("Intake/RollersTargetRadPerSec", rollersTargetRadPerSec);

        // 3D poses
        Pose3d intakePose = calculateIntakePose(pivotRad);
        Pose3d hooperPose = calculateHooperPose(pivotRad);
        Logger.recordOutput("Intake/HopperDisplacementMeters", hooperDisplacementMeters);
        Logger.recordOutput("Intake/Pose3d", intakePose);
        Logger.recordOutput("Intake/HopperPose3d", hooperPose);
        ReblitzMechanism3d.getInstance().setIntakePose3d(intakePose);
        ReblitzMechanism3d.getInstance().setHooperPose3d(hooperPose);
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
        s.onEnter(() -> {
            Logger.recordOutput("Intake/Transition", systemState + " -> " + state + " (wanted=" + wantedState + ")");
            Logger.recordOutput("Intake/TransitionCount", ++transitionCount);
            System.out.println("[Intake] " + systemState + " -> " + state + " (wanted=" + wantedState + ")");
            systemState = state;
            stateEnteredTimestamp = Logger.getTimestamp();
        });
        return s;
    }

    /**
     * Builds a command that runs {@code action} every loop until the state machine
     * cancels it.
     */
    private Command loopCommand(String name, Runnable action) {
        return run(coroutine -> {
            while (true) {
                Logger.recordOutput("Intake/ActiveCommand", name);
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
            // Already homed (e.g. the machine restarted after a disable): finish right
            // away.
            if (homed) {
                return;
            }

            long start = Logger.getTimestamp();
            long last = start;
            long stalledSince = start;
            double setpointRad = inputs.pivotPositionRad;

            setCoastMode();
            Logger.recordOutput("Intake/Event", "homingStart");
            Logger.recordOutput("Intake/Homing/Active", true);

            while (true) {
                commandPivotPosition(setpointRad);
                coroutine.yield();

                long now = Logger.getTimestamp();
                setpointRad += IntakeConstants.PIVOT_HOMING_RAMP_RAD_PER_SEC * (now - last) * 1e-6;
                last = now;

                boolean spinningUp = now - start < IntakeConstants.PIVOT_HOMING_SPINUP_TIME_SEC * 1e6;
                boolean moving = Math.abs(
                        inputs.pivotVelocityRadPerSec) >= IntakeConstants.PIVOT_HOMING_VELOCITY_THRESHOLD_RAD_PER_SEC;
                Logger.recordOutput("Intake/ActiveCommand", "Intake Homing");
                Logger.recordOutput("Intake/Homing/ElapsedSec", (now - start) * 1e-6);
                Logger.recordOutput("Intake/Homing/SetpointRad", setpointRad);
                Logger.recordOutput("Intake/Homing/SpinningUp", spinningUp);
                Logger.recordOutput("Intake/Homing/Moving", moving);
                Logger.recordOutput("Intake/Homing/StalledSec", (now - stalledSince) * 1e-6);
                if (spinningUp || moving) {
                    stalledSince = now;
                } else if (now - stalledSince >= IntakeConstants.PIVOT_HOMING_SETTLE_TIME_SEC * 1e6) {
                    break;
                }
            }

            setBrakeMode();
            io.resetPivotPosition(IntakeConstants.PIVOT_HOMED_RAD);
            commandPivotPosition(IntakeConstants.PIVOT_HOMED_RAD);
            homed = true;
            Logger.recordOutput("Intake/Homing/Active", false);
            Logger.recordOutput("Intake/Homing/ZeroedAtRad", IntakeConstants.PIVOT_HOMED_RAD);
            Logger.recordOutput("Intake/Homing/DurationSec", (Logger.getTimestamp() - start) * 1e-6);
            Logger.recordOutput("Intake/Event", "homingDone");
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
        commandPivotPosition(IntakeConstants.PIVOT_STOWED_RAD);
        commandRollersVelocity(IntakeConstants.ROLLERS_HOLD_RAD_PER_SEC);
    }

    /** Extends the pivot and keeps the rollers stopped. */
    private void applyDeploy() {
        commandPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
        commandRollersOpenLoop(0.0);
    }

    /** Deploys the pivot and pulls game pieces in. */
    private void applyIntake() {
        commandPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
        commandRollersVelocity(IntakeConstants.ROLLERS_INTAKE_RAD_PER_SEC);
    }

    /** Deploys the pivot and pushes game pieces out. */
    private void applyOuttake() {
        commandPivotPosition(IntakeConstants.PIVOT_DEPLOYED_RAD);
        commandRollersVelocity(IntakeConstants.ROLLERS_OUTTAKE_RAD_PER_SEC);
    }

    /** Stops the pivot and rollers. */
    private void applyIdle() {
        setCoastMode();
    }

    // ------------------------------------------------------------------
    // Logged IO commands
    // ------------------------------------------------------------------

    private void commandPivotPosition(double positionRad) {
        pivotTargetRad = positionRad;
        Logger.recordOutput("Intake/Setpoints/PivotMode", "POSITION");
        Logger.recordOutput("Intake/Setpoints/PivotPositionRad", positionRad);
        Logger.recordOutput("Intake/Setpoints/PivotPositionDeg", Units.radiansToDegrees(positionRad));
        io.setPivotPosition(positionRad);
    }

    @SuppressWarnings("unused")
    private void commandPivotOpenLoop(double output) {
        Logger.recordOutput("Intake/Setpoints/PivotMode", "OPEN_LOOP");
        Logger.recordOutput("Intake/Setpoints/PivotOpenLoop", output);
        io.setPivotOpenLoop(output);
    }

    private void commandRollersVelocity(double velocityRadPerSec) {
        rollersTargetRadPerSec = velocityRadPerSec;
        Logger.recordOutput("Intake/Setpoints/RollersMode", "VELOCITY");
        Logger.recordOutput("Intake/Setpoints/RollersVelocityRadPerSec", velocityRadPerSec);
        io.setRollersVelocity(velocityRadPerSec);
    }

    private void commandRollersOpenLoop(double output) {
        rollersTargetRadPerSec = 0.0;
        Logger.recordOutput("Intake/Setpoints/RollersMode", "OPEN_LOOP");
        Logger.recordOutput("Intake/Setpoints/RollersOpenLoop", output);
        io.setRollersOpenLoop(output);
    }

    // ------------------------------------------------------------------
    // Public API
    // ------------------------------------------------------------------

    /**
     * Returns the state machine command. Schedule it once (for example at robot
     * init); it has no requirements of its own, so it cannot be used as a default
     * command.
     */
    public Command getStateMachine() {
        return stateMachine;
    }

    /**
     * Requests a new {@link WantedState}. Takes effect on the next scheduler loop.
     */
    public void setWantedState(WantedState wantedState) {
        if (wantedState == WantedState.HOME) {
            homed = false;
        }
        if (wantedState != this.wantedState) {
            Logger.recordOutput("Intake/WantedStateRequest", this.wantedState + " -> " + wantedState);
            System.out.println("[Intake] wanted " + this.wantedState + " -> " + wantedState);
        }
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
        return homed;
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
        neutralMode = "BRAKE";
        io.setBrakeControl();
    }

    /** Switches all intake motors to coast mode. */
    public void setCoastMode() {
        neutralMode = "COAST";
        io.setCoastControl();
    }
}