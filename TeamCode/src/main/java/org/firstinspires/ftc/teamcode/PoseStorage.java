package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Hands the robot's final pose and turret angle from an autonomous to the TeleOp.
 *
 * Static fields live as long as the Robot Controller app, so they survive switching OpModes.
 * They're lost if the robot is power-cycled or the app restarts; TeleOp then falls back to its
 * fixed start pose. TeleOp clears them when it starts, so a second TeleOp run without an auto
 * in between doesn't reuse stale data.
 */
public final class PoseStorage {

    private PoseStorage() {}

    /** Last robot pose recorded by an autonomous, or null if none. */
    private static Pose pose = null;
    /** Last turret angle (radians, robot-relative, CCW+), or NaN if the auto didn't track it. */
    private static double turretAngle = Double.NaN;

    /** Call every loop in an autonomous. Pass Double.NaN for turretAngle if the auto has no turret. */
    public static void save(Pose robotPose, double turretAngleRad) {
        pose = robotPose;
        turretAngle = turretAngleRad;
    }

    public static boolean hasPose() { return pose != null; }
    public static Pose getPose() { return pose; }

    public static boolean hasTurretAngle() { return !Double.isNaN(turretAngle); }
    public static double getTurretAngle() { return turretAngle; }

    public static void clear() {
        pose = null;
        turretAngle = Double.NaN;
    }
}
