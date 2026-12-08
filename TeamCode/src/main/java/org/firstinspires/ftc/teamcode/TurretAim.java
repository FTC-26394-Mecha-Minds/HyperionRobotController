package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Keeps the turret (and the shooter on it) pointed at the hive on the robot's side of the field.
 *
 * How it works, every loop:
 *  1. Take the robot's field pose from Pedro (x, y in inches, heading in radians).
 *  2. Pick the target hive: the one on the same side of the SWITCH_Y line as the robot center.
 *  3. Compute the field angle from the turret to the hive, subtract the robot heading
 *     -> the angle the turret must be at relative to the robot.
 *  4. Pick the equivalent angle (+/- 360 deg) that is inside the turret's soft limits and closest
 *     to where the turret already is (so it never spins through the wire-wrap limit).
 *  5. PD controller + static friction (kS) + feedforward that cancels robot rotation.
 *
 * All public static fields are editable live in FTC Dashboard (192.168.43.1:8080/dash) under "TurretAim".
 *
 * IMPORTANT: The turret encoder is zeroed in the constructor, so the turret MUST be pointing
 * straight toward the robot's front when the OpMode is initialized.
 */
@Config
public class TurretAim {

    // ======================= CONFIGURE THESE =======================

    /** Hive positions in Pedro field coordinates (inches). */
    // blue x pos 85
    public static double HIVE_A_X = 58;
    public static double HIVE_A_Y = 60;
    public static double HIVE_B_X = 58;
    public static double HIVE_B_Y = 80;

    /** Field Y line where the target switches hives. Robot center below -> hive below, above -> hive above. */
    public static double SWITCH_Y = 72;

    /** goBILDA 5203 435 RPM Yellow Jacket: 384.5 encoder ticks per motor output shaft rev. */
    public static double MOTOR_TICKS_PER_REV = 384.5;
    /** Motor revolutions per ONE turret revolution. */
    public static double TURRET_GEAR_RATIO = 2.75;

    /** Soft limits relative to robot-forward (degrees). Keep inside your wiring's range. */
    public static double MIN_ANGLE_DEG = -260;
    public static double MAX_ANGLE_DEG = 100;
    /**
     * Set so that POSITIVE power turns the turret COUNTER-CLOCKWISE when viewed from above
     * (same direction as positive heading in Pedro). Only read at INIT (changing it mid-run
     * would flip the encoder sign), so re-init after editing it.
     */
    public static boolean MOTOR_REVERSED = false;

    /** Turret pivot relative to robot center, ROBOT frame (inches): +x = toward robot front, +y = robot left. Not field axes. */
    public static double TURRET_OFFSET_X = 3;
    public static double TURRET_OFFSET_Y = 0;

    /** Controller gains (power units). */
    public static double kP = 1.2;          // power per radian of error
    public static double kD = 0;          // power per (rad/s) of error rate - damps overshoot so kP can go higher
    public static double kS = 0.08;         // minimum power to overcome friction
    public static double kRotationFF = 1.0; // 1.0 = fully cancel robot rotation, 0 = disable
    public static double MAX_POWER = 1;
    public static double TOLERANCE_DEG = 1.0;

    // ================================================================

    public enum Hive { A, B }

    private final DcMotorEx motor;

    private boolean enabled = true;
    private Hive currentTarget = Hive.A;
    private double targetAngle = 0;     // radians, robot-relative, within limits
    private double angle = 0;           // radians, cached once per update()
    private double velocity = 0;        // rad/s, cached once per update()
    private double errorRate = 0;       // rad/s
    private double lastPower = 0;
    private double distanceToTarget = 0; // inches, turret pivot to current hive
    private double manualPower = 0;      // used only while aim is off
    private double angleOffset = 0;      // radians, added to the encoder angle (see setCurrentAngle)

    /** Zeroes the turret encoder: the turret must point straight at the robot's front right now. */
    public TurretAim(HardwareMap hardwareMap, String motorName) {
        this(hardwareMap, motorName, true);
    }

    /**
     * @param resetEncoder true = zero the encoder (turret must face forward now).
     *                     false = keep the hub's current encoder count. Use this right after an auto that
     *                     zeroed it: the hub keeps counting between OpModes, so the angle stays correct even
     *                     if the turret moved after the auto's last loop (e.g. force stop).
     */
    public TurretAim(HardwareMap hardwareMap, String motorName, boolean resetEncoder) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (resetEncoder) motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        angle = motor.getCurrentPosition() / ticksPerRadian();
    }

    /** Computed live so gear ratio edits in Dashboard apply immediately. */
    private static double ticksPerRadian() {
        return MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO / (2 * Math.PI);
    }

    /** 435 RPM free speed divided by the gear ratio, in rad/s at the turret. */
    private static double maxTurretRadPerSec() {
        return 435.0 / 60.0 * 2 * Math.PI / TURRET_GEAR_RATIO;
    }

    /**
     * Call once per loop after updating the localizer (and clearing the bulk cache).
     *
     * @param robotPose     robot field pose (inches, radians)
     * @param robotOmega    robot angular velocity (rad/s), from the localizer's velocity().omega
     */
    public void update(Pose robotPose, double robotOmega) {
        // Read the encoder once per loop.
        double tpr = ticksPerRadian();
        angle = motor.getCurrentPosition() / tpr + angleOffset;
        velocity = motor.getVelocity() / tpr;

        // Field position of the turret pivot.
        double cos = Math.cos(robotPose.heading());
        double sin = Math.sin(robotPose.heading());
        double turretX = robotPose.x() + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin;
        double turretY = robotPose.y() + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos;

        // Pick the hive on the same side of the SWITCH_Y line as the robot center.
        boolean robotBelowLine = robotPose.y() < SWITCH_Y;
        boolean hiveABelowLine = HIVE_A_Y < SWITCH_Y;
        currentTarget = (robotBelowLine == hiveABelowLine) ? Hive.A : Hive.B;
        double hiveX = currentTarget == Hive.A ? HIVE_A_X : HIVE_B_X;
        double hiveY = currentTarget == Hive.A ? HIVE_A_Y : HIVE_B_Y;

        // Angle to the hive, relative to the robot.
        double fieldAngle = Math.atan2(hiveY - turretY, hiveX - turretX);
        distanceToTarget = Math.hypot(hiveX - turretX, hiveY - turretY);
        double desired = Angle.normalizeSigned(fieldAngle - robotPose.heading());
        targetAngle = chooseReachableAngle(desired, angle);

        // How fast the error is changing. The target moves at about -robotOmega relative to
        // the robot (robot spins one way, target appears to spin the other), the turret at velocity.
        errorRate = -robotOmega - velocity;

        if (!enabled) {
            // Aim off: manual power (0 unless the driver is using setManualPower). Soft limits are NOT
            // applied here on purpose - manual mode is for when the angle reading itself is wrong.
            motor.setPower(manualPower);
            lastPower = manualPower;
            return;
        }

        double error = targetAngle - angle;
        double power = kP * error + kD * errorRate;
        if (Math.abs(error) > Math.toRadians(TOLERANCE_DEG)) {
            power += Math.signum(error) * kS;
        }
        // If the robot spins CCW at omega, the turret must spin CW at omega relative to the robot.
        power += kRotationFF * (-robotOmega / maxTurretRadPerSec());

        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));

        // Never drive further past a soft limit.
        if ((angle >= Math.toRadians(MAX_ANGLE_DEG) && power > 0)
                || (angle <= Math.toRadians(MIN_ANGLE_DEG) && power < 0)) {
            power = 0;
        }

        motor.setPower(power);
        lastPower = power;
    }

    /** Of desired, desired+2pi, desired-2pi: the one inside the limits closest to current. */
    private double chooseReachableAngle(double desired, double current) {
        double min = Math.toRadians(MIN_ANGLE_DEG);
        double max = Math.toRadians(MAX_ANGLE_DEG);
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double candidate = desired + k * 2 * Math.PI;
            if (candidate < min || candidate > max) continue;
            if (Double.isNaN(best) || Math.abs(candidate - current) < Math.abs(best - current)) {
                best = candidate;
            }
        }
        if (Double.isNaN(best)) {
            // Target is in the dead zone behind the limits: hold at the nearest limit.
            best = Math.max(min, Math.min(max, desired));
        }
        return best;
    }

    /** Turret angle relative to robot-forward, radians (CCW positive), as of the last update(). */
    public double getAngle() { return angle; }
    /** Turret angular velocity relative to the robot, rad/s, as of the last update(). */
    public double getVelocity() { return velocity; }
    public double getTargetAngle() { return targetAngle; }
    public double getError() { return targetAngle - angle; }
    public double getErrorRate() { return errorRate; }
    /** Distance from the turret pivot to the current target hive, inches (as of the last update()). */
    public double getDistanceToTarget() { return distanceToTarget; }
    public double getLastPower() { return lastPower; }
    public Hive getCurrentTarget() { return currentTarget; }
    public boolean isOnTarget() { return Math.abs(getError()) < Math.toRadians(TOLERANCE_DEG); }
    public int getTicks() { return (int) Math.round(angle * ticksPerRadian()); }

    /**
     * Tell the turret where it is right now (radians, robot-relative, CCW+), instead of assuming it
     * faces robot-forward at INIT. Used by TeleOp to continue from the angle the auto ended at.
     */
    public void setCurrentAngle(double angleRad) {
        angleOffset = angleRad - motor.getCurrentPosition() / ticksPerRadian();
        angle = angleRad;
    }

    public void setEnabled(boolean enabled) { this.enabled = enabled; }
    /** Power used while aim is off (-1..1, CCW/left positive). Ignored while aim is on. */
    public void setManualPower(double power) { manualPower = Math.max(-1, Math.min(1, power)); }
    public boolean isEnabled() { return enabled; }

    public void stop() { motor.setPower(0); }
}
