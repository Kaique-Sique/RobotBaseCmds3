/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */


package br.com.megazord7563.constants;


import org.wpilib.framework.RobotBase;

/**
 * This class defines general configs and runtime for be used on advantageKit. when running
 * on a real controller Mode is always equeal real. 
 * Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class RobotConstants {
  public static final Mode SIM_MODE = Mode.SIM;
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;
  public static final double LOOP_PERIOD_SECS = 0.01;
  public static final int DRIVER_CONTROLLER_PORT = 0;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
