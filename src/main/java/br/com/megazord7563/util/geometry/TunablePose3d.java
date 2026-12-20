package br.com.megazord7563.util.geometry;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

import br.com.megazord7563.util.LoggedTunableNumber;

/**
 * Defines tunable 3D coordinates and rotations for a mechanism.
 */
public class TunablePose3d {

    private final LoggedTunableNumber x;
    private final LoggedTunableNumber y;
    private final LoggedTunableNumber z;

    private final LoggedTunableNumber roll;
    private final LoggedTunableNumber pitch;
    private final LoggedTunableNumber yaw;

    public TunablePose3d(String key) {
        x = new LoggedTunableNumber(key + "/X", 0.0);
        y = new LoggedTunableNumber(key + "/Y", 0.0);
        z = new LoggedTunableNumber(key + "/Z", 0.0);

        roll = new LoggedTunableNumber(key + "/Roll", 0.0);
        pitch = new LoggedTunableNumber(key + "/Pitch", 0.0);
        yaw = new LoggedTunableNumber(key + "/Yaw", 0.0);
    }

    public Pose3d get() {
        return new Pose3d(
                new Translation3d(x.get(), y.get(), z.get()),
                new Rotation3d(
                        Math.toRadians(roll.get()),
                        Math.toRadians(pitch.get()),
                        Math.toRadians(yaw.get())));
    }
}