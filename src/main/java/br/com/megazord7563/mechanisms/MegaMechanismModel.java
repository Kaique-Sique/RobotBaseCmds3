/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.mechanisms;

/**
 * Common model for every Megazord mechanism (drive, elevator, intake, etc.).
 *
 * <p>Mechanisms are registered in {@code Systems}, which calls these hooks at the right moments.
 * Every method has an empty default implementation, so a mechanism only overrides what it needs.
 */
public interface MegaMechanismModel {

  /**
   * Called once per robot loop, on the real robot and in simulation. Put sensor reading, logging
   * and state updates here.
   */
  public default void periodic() {}

  /**
   * Called once per robot loop only in simulation, after {@link #periodic()}. Use it for physics
   * updates that do not exist on the real robot.
   */
  public default void simulationPeriodic() {}

  /** Called once when the robot goes from disabled to enabled. */
  public default void onEnable() {}

  /** Called once when the robot goes from enabled to disabled. */
  public default void onDisable() {}

  /**
   * Returns the mechanism name, used as the prefix of log keys and in alerts.
   *
   * <p>Defaults to the simple class name (for example, {@code "Drive"}). It is not called {@code
   * getName()} to avoid a conflict with a method of the same name in {@code Mechanism}.
   *
   * @return the mechanism name
   */
  public default String getMechanismName() {
    return getClass().getSimpleName();
  }
}