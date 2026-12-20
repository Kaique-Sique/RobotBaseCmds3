/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms.shooter.hood;

import br.com.megazord7563.ReblitzMechanism3d;
import br.com.megazord7563.constants.HoodConstants;
import br.com.megazord7563.lib.ShootCalculator;
import br.com.megazord7563.lib.framework.MechanismModel;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Hood mechanism driven by a single Kraken X44 through a 15:1 reduction.
 *
 * <p>
 * Behavior is modeled as a Commands v3 {@link StateMachine}. Other code
 * requests a {@link WantedState}; the machine runs the matching
 * {@link SystemState}. The machine always starts in {@link SystemState#HOMING},
 * and the other states are only reachable once homing has completed.
 *
 * <p>
 * Homing cannot be interrupted by any request. When it finishes, the wanted
 * state is always reset to {@link WantedState#IDLE} and the machine goes to
 * {@link SystemState#IDLE}.
 *
 * <p>
 * The position used by {@link SystemState#HOLDING_POSITION} is set with
 * {@link #setTargetPosition(double)}. The position used by
 * {@link SystemState#SHOOTING} comes from the shooting calculation.
 */
public class Hood implements MechanismModel {
    /** States that other subsystems and commands can request. */
    public enum WantedState {
        /** Stop the motor (coast). */
        IDLE,
        /**
         * Re-run the homing routine; when finished the wanted state is always set
         * to {@link #IDLE} and the machine goes to IDLE.
         */
        HOME,
        /** Hold the last position requested with {@link Hood#setTargetPosition}. */
        HOLD_POSITION,
        /** Position the hood using the shooting calculation. */
        SHOOTING
    }

    /** States the mechanism is actually executing, logged for debugging. */
    public enum SystemState {
        IDLE,
        HOMING,
        HOLDING_POSITION,
        SHOOTING
    }

    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
    private final StateMachine stateMachine = new StateMachine("Hood");
    private static final Translation3d HOOD_PIVOT = computePivot();

    private WantedState wantedState = WantedState.IDLE;
    private int transitionCount = 0;
    private SystemState systemState = SystemState.HOMING;

    /** Timestamp (microseconds) of the last state entry. */
    private long stateEnteredTimestamp = Logger.getTimestamp();

    /** Last neutral mode commanded, for logging. */
    private String neutralMode = "UNKNOWN";

    /**
     * Whether the pivot encoder has been zeroed. Survives disable/enable cycles.
     */
    private boolean homed = false;

    /** Last position goal requested, in radians. */
    private double targetPositionRad = HoodConstants.HOOD_MIN_ANGLE_RAD;

    /** Hood angle (radians) computed for shooting, used by {@link SystemState#SHOOTING}. */
    private double shootingTargetPositionRad = HoodConstants.HOOD_MIN_ANGLE_RAD;

    /**
     * Creates the hood and builds its state machine.
     *
     * @param io hardware abstraction for the hood motor
     */
    public Hood(HoodIO io) {
        this.io = io;

        // 1. Define every state first.
        var homing = addState(SystemState.HOMING, homingCommand());
        var idle = addState(SystemState.IDLE, loopCommand("Hood Idle", this::applyIdle));
        var holdPosition = addState(SystemState.HOLDING_POSITION,
                loopCommand("Hood Hold Position", this::applyHoldPosition));
        var shooting = addState(SystemState.SHOOTING,
                loopCommand("Hood Shooting", this::applyShooting));

        // 2. Homing finishes on its own and ALWAYS goes to IDLE.
        homing.switchTo(idle).whenCompleteAnd(() -> true);

        // 3. Requests that can interrupt the current state (HOMING is never a source).
        bind(homing, WantedState.HOME, idle, holdPosition, shooting);
        bind(idle, WantedState.IDLE, holdPosition, shooting, homing);
        bind(holdPosition, WantedState.HOLD_POSITION, idle, shooting);
        bind(shooting, WantedState.SHOOTING, idle, holdPosition);

        stateMachine.setInitialState(homing);
    }

    /**
     * Permite a transição para {@code target} (quando {@code wanted} for pedido)
     * somente a partir dos estados em {@code sources}.
     */
    private void bind(StateMachine.State target, WantedState wanted, StateMachine.State... sources) {
        stateMachine.switchFromAny(sources).to(target).when(() -> wantedState == wanted);
    }

    /**
     * Adds a state to the machine and records {@code state} as the active
     * {@link SystemState} on entry.
     */
    private StateMachine.State addState(SystemState state, Command command) {
        var s = stateMachine.addState(command);
        s.onEnter(() -> {
            Logger.recordOutput("Hood/Transition", systemState + " -> " + state + " (wanted=" + wantedState + ")");
            Logger.recordOutput("Hood/TransitionCount", ++transitionCount);
            System.out.println("[Hood] " + systemState + " -> " + state + " (wanted=" + wantedState + ")");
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
                Logger.recordOutput("Hood/ActiveCommand", name);
                action.run();
                coroutine.yield();
            }
        })
                .named(name);
    }

    /**
     * Builds the homing command: drives the hood toward the hard stop with a low
     * constant open-loop output, waits until it stalls, then zeroes the encoder.
     * The command finishes by itself, which triggers the transition out of
     * {@link SystemState#HOMING} (always to {@link SystemState#IDLE}).
     */
    private Command homingCommand() {
        return run(coroutine -> {
            // Already homed (e.g. the machine restarted after a disable): finish right
            // away.
            if (homed) {
                finishHoming();
                return;
            }

            long start = Logger.getTimestamp();
            long stalledSince = start;

            setCoastMode();
            Logger.recordOutput("Hood/Event", "homingStart");
            Logger.recordOutput("Hood/Homing/Active", true);
            Logger.recordOutput("Hood/Homing/Output", HoodConstants.HOOD_HOMING_OUTPUT);

            while (true) {
                commandOpenLoop(HoodConstants.HOOD_HOMING_OUTPUT);
                coroutine.yield();

                long now = Logger.getTimestamp();
                boolean spinningUp = now - start < HoodConstants.HOOD_HOMING_SPINUP_TIME_SEC * 1e6;
                boolean moving = Math.abs(
                        inputs.velocityRadPerSec) >= HoodConstants.HOOD_HOMING_VELOCITY_THRESHOLD_RAD_PER_SEC;
                Logger.recordOutput("Hood/ActiveCommand", "Hood Homing");
                Logger.recordOutput("Hood/Homing/ElapsedSec", (now - start) * 1e-6);
                Logger.recordOutput("Hood/Homing/SpinningUp", spinningUp);
                Logger.recordOutput("Hood/Homing/Moving", moving);
                Logger.recordOutput("Hood/Homing/StalledSec", (now - stalledSince) * 1e-6);
                if (spinningUp || moving) {
                    stalledSince = now;
                } else if (now - stalledSince >= HoodConstants.HOOD_HOMING_SETTLE_TIME_SEC * 1e6) {
                    break;
                }
            }

            setBrakeMode();
            io.resetPosition(HoodConstants.HOOD_HOMED_RAD);
            targetPositionRad = HoodConstants.HOOD_HOMED_RAD;
            commandPosition(HoodConstants.HOOD_HOMED_RAD);
            homed = true;
            Logger.recordOutput("Hood/Homing/Active", false);
            Logger.recordOutput("Hood/Homing/ZeroedAtRad", HoodConstants.HOOD_HOMED_RAD);
            Logger.recordOutput("Hood/Homing/DurationSec", (Logger.getTimestamp() - start) * 1e-6);
            Logger.recordOutput("Hood/Event", "homingDone");
            finishHoming();
        })
                .named("Hood Homing");
    }

    /** After homing the wanted state is always IDLE, whatever was requested before. */
    private void finishHoming() {
        wantedState = WantedState.IDLE;
    }

    // ------------------------------------------------------------------
    // State actions
    // ------------------------------------------------------------------

    /** Stops the hood motor. */
    private void applyIdle() {
        setCoastMode();
    }

    /** Holds the hood at the last requested target position. */
    private void applyHoldPosition() {
        commandPosition(targetPositionRad);
    }

    /** Positions the hood for shooting. */
    private void applyShooting() {
        shootingTargetPositionRad = ShootCalculator.getInstance().getHoodAngleRad();

        double clamped = Math.clamp(
                shootingTargetPositionRad,
                HoodConstants.HOOD_MIN_ANGLE_RAD,
                HoodConstants.HOOD_MAX_ANGLE_RAD);
        Logger.recordOutput("Hood/ShootingTargetRad", clamped);
        commandPosition(clamped);
    }

    // ------------------------------------------------------------------
    // Logged IO commands
    // ------------------------------------------------------------------

    private void commandPosition(double positionRad) {
        Logger.recordOutput("Hood/Setpoints/Mode", "POSITION");
        Logger.recordOutput("Hood/Setpoints/PositionRad", positionRad);
        Logger.recordOutput("Hood/Setpoints/PositionDeg", Units.radiansToDegrees(positionRad));
        io.setPosition(positionRad);
    }

    private void commandOpenLoop(double output) {
        Logger.recordOutput("Hood/Setpoints/Mode", "OPEN_LOOP");
        Logger.recordOutput("Hood/Setpoints/OpenLoop", output);
        io.setOpenLoop(output);
    }

    // ------------------------------------------------------------------
    // Periodic / simulation pose
    // ------------------------------------------------------------------

    /** Updates IO inputs and logs telemetry. */
    @Override
    public void periodic() {
        // The state commands require this mechanism, and mechanisms are not
        // controllable while disabled, so the Scheduler cancels the whole state
        // machine on every disable. Schedule it again whenever the robot is enabled
        // (a no-op if it is already running).
        if (RobotState.isEnabled()) {
            Scheduler.getDefault().schedule(stateMachine);
        }

        io.updateInputs(inputs);
        Logger.processInputs("Hood", inputs);

        // State
        Logger.recordOutput("Hood/WantedState", wantedState);
        Logger.recordOutput("Hood/SystemState", systemState);
        Logger.recordOutput("Hood/TimeInStateSec", (Logger.getTimestamp() - stateEnteredTimestamp) * 1e-6);
        Logger.recordOutput("Hood/Enabled", RobotState.isEnabled());
        Logger.recordOutput("Hood/Homed", homed);
        Logger.recordOutput("Hood/StateMachineRunning", Scheduler.getDefault().isRunning(stateMachine));
        Logger.recordOutput("Hood/NeutralMode", neutralMode);

        // Targets and tracking
        double positionRad = getPositionRad();
        Logger.recordOutput("Hood/PositionDeg", Units.radiansToDegrees(positionRad));
        Logger.recordOutput("Hood/TargetPositionRad", targetPositionRad);
        Logger.recordOutput("Hood/TargetPositionDeg", Units.radiansToDegrees(targetPositionRad));
        Logger.recordOutput("Hood/ShootingTargetPositionRad", shootingTargetPositionRad);
        Logger.recordOutput("Hood/PositionErrorRad", positionRad - targetPositionRad);
        Logger.recordOutput("Hood/PositionErrorDeg", Units.radiansToDegrees(positionRad - targetPositionRad));
        Logger.recordOutput("Hood/AtGoal", isAtGoal());
        Logger.recordOutput("Hood/AtMinAngle", isPositionAt(HoodConstants.HOOD_MIN_ANGLE_RAD));
        Logger.recordOutput("Hood/AtMaxAngle", isPositionAt(HoodConstants.HOOD_MAX_ANGLE_RAD));

        // 3D pose
        Pose3d hoodPose = calculateHoodPose(positionRad);
        Logger.recordOutput("Hood/Pose3d", hoodPose);
        ReblitzMechanism3d.getInstance().setHoodPose3d(hoodPose);
    }

    /** Solves {@code offset = P - R(angle) * P} for the pivot point {@code P}. */
    private static Translation3d computePivot() {
        double angle = HoodConstants.HOOD_ROTATION_SIGN * HoodConstants.HOOD_REFERENCE_ANGLE_RAD;
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double ty = HoodConstants.HOOD_REFERENCE_OFFSET_Y_METERS;
        double tz = HoodConstants.HOOD_REFERENCE_OFFSET_Z_METERS;
        double det = 2.0 - 2.0 * cos;

        double py = ((1.0 - cos) * ty - sin * tz) / det;
        double pz = (sin * ty + (1.0 - cos) * tz) / det;
        return new Translation3d(0.0, py, pz);
    }

    /**
     * Calculates the hood pose by rotating the model about its pivot axis,
     * relative to the angle at which the model was exported. At that angle the
     * pose is exactly {@link Pose3d#ZERO}.
     *
     * @param angleRad current hood angle in radians
     * @return updated hood pose
     */
    private Pose3d calculateHoodPose(double angleRad) {
        double clampedRad = Math.clamp(
                angleRad,
                HoodConstants.HOOD_MIN_ANGLE_RAD,
                HoodConstants.HOOD_MAX_ANGLE_RAD);

        Rotation3d rotation = new Rotation3d(HoodConstants.HOOD_ROTATION_SIGN * clampedRad, 0.0, 0.0);
        return new Pose3d(HOOD_PIVOT.minus(HOOD_PIVOT.rotateBy(rotation)), rotation);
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
            Logger.recordOutput("Hood/WantedStateRequest", this.wantedState + " -> " + wantedState);
            System.out.println("[Hood] wanted " + this.wantedState + " -> " + wantedState);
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
     * Sets the position used by {@link SystemState#HOLDING_POSITION}. The goal is
     * clamped to the hood travel and takes effect on the next scheduler loop.
     */
    public void setTargetPosition(double positionRad) {
        double clamped = Math.clamp(
                positionRad, HoodConstants.HOOD_MIN_ANGLE_RAD, HoodConstants.HOOD_MAX_ANGLE_RAD);
        if (clamped != targetPositionRad || clamped != positionRad) {
            Logger.recordOutput("Hood/TargetRequestRad", positionRad);
            Logger.recordOutput("Hood/TargetRequestClamped", clamped != positionRad);
        }
        targetPositionRad = clamped;
    }

    /** Returns {@code true} once the encoder has been zeroed. */
    public boolean isHomed() {
        return homed;
    }

    /** Returns the latest measured hood angle in radians. */
    public double getPositionRad() {
        return inputs.positionRad;
    }

    /** Returns the last position goal requested, in radians. */
    public double getTargetPositionRad() {
        return targetPositionRad;
    }

    /** Returns the hood angle computed for shooting, in radians. */
    public double getShootingTargetPositionRad() {
        return shootingTargetPositionRad;
    }

    /**
     * Returns {@code true} if the hood is within tolerance of {@code targetRad}.
     */
    public boolean isPositionAt(double targetRad) {
        return Math.abs(inputs.positionRad - targetRad) <= HoodConstants.HOOD_TOLERANCE_RAD;
    }

    /**
     * Returns {@code true} if the hood is within tolerance of the last position
     * goal.
     */
    public boolean isAtGoal() {
        return isPositionAt(targetPositionRad);
    }

    /** Switches the hood motor to brake mode. */
    public void setBrakeMode() {
        neutralMode = "BRAKE";
        io.setBrakeControl();
    }

    /** Switches the hood motor to coast mode. */
    public void setCoastMode() {
        neutralMode = "COAST";
        io.setCoastControl();
    }
}