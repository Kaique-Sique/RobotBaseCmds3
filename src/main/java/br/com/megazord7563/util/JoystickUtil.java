/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

public class JoystickUtil {
    private JoystickUtil(){}

    /**
     * Converts joystick x/y inputs into a translation vector.
     *
     * <p>The deadband is NOT applied here: the caller must apply it to each axis before calling.
     */
    public static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
        double linearMagnitude = Math.hypot(x, y);
        Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

        // Square magnitude for more precise control
        linearMagnitude = linearMagnitude * linearMagnitude;

        // Return new linear velocity
        return new Pose2d(Translation2d.ZERO, linearDirection)
            .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.ZERO))
            .getTranslation();
    }
}