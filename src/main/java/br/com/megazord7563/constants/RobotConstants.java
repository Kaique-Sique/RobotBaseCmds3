/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.constants;

import org.wpilib.framework.RobotBase;

/**
 * General configuration and runtime mode, used by AdvantageKit.
 *
 * <p>When running on a real robot the mode is always {@link Mode#REAL}. Change the value of {@link
 * #SIM_MODE} to switch between {@link Mode#SIM} (physics simulation) and {@link Mode#REPLAY} (log
 * replay from a file).
 */
public final class RobotConstants {
  private RobotConstants() {}

  /** Mode used when the code is not running on a real robot. */
  public static final Mode SIM_MODE = Mode.SIM;

  /** Mode the code is running in: always REAL on a robot, {@link #SIM_MODE} otherwise. */
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

  /**
   * Robot loop period in seconds. It is passed to the robot base class in {@code Robot()}, and also
   * used for discretization, the PathPlanner controller and the simulation step, so all of them
   * stay in sync with the real loop.
   */
  public static final double LOOP_PERIOD_SECS = 0.01;

  /** Driver controller USB port. */
  public static final int DRIVER_CONTROLLER_PORT = 0;
  public static final double DEADBAND = 0.1;

  /** Robot execution modes. */
  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
