package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Drive around with gamepad1 while the turret stays locked on the hive on your side of the field.
 *
 * SETUP: point the turret straight forward and place the robot at the start pose before pressing INIT.
 *
 * FTC Dashboard: connect to the robot's Wi-Fi and open http://192.168.43.1:8080/dash
 *   - "Configuration" panel: edit TurretAim (gains, hives, limits...) and TurretAimTest (start pose) live.
 *   - "Graph" panel: plot turret angle/target/error/power to tune kP and kD.
 *
 * Controls (gamepad1):
 *   sticks        - drive (same as TeleOp)
 *   A             - toggle auto-aim on/off (off = turret motor at 0 power)
 *   dpad_left     - reset robot pose to the start pose (re-sync if odometry drifts)
 */
@Config
@TeleOp(name = "Turret Auto-Aim Test", group = "Test")
public class TurretAimTest extends LinearOpMode {

    // Start pose in Pedro field coordinates.
    // Heading 90 deg = robot front facing up the field (+Y). Heading 0 would mean facing +X (sideways).
    public static double START_X = 58;
    public static double START_Y = 7;
    public static double START_HEADING_DEG = 90;

    public static double DRIVE_MAX_SPEED = 1;
    public static double DROPPER_POSITION = 0.2;

    private static Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        // Send telemetry to both the Driver Station and FTC Dashboard.
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Bulk reads: one read per hub per loop instead of one per encoder call.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Only the localizer is used, so driving stays exactly like your TeleOp.
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(startPose());

        TurretAim turret = new TurretAim(hardwareMap, "turret");

        DcMotor fL = hardwareMap.dcMotor.get("fL");
        DcMotor bL = hardwareMap.dcMotor.get("bL");
        DcMotor fR = hardwareMap.dcMotor.get("fR");
        DcMotor bR = hardwareMap.dcMotor.get("bR");
        fR.setDirection(DcMotor.Direction.REVERSE);
        bR.setDirection(DcMotor.Direction.REVERSE);

        Servo leftDropper = hardwareMap.get(Servo.class, "leftDropper");
        Servo rightDropper = hardwareMap.get(Servo.class, "rightDropper");
        rightDropper.setDirection(Servo.Direction.REVERSE);

        boolean lastA = false;

        telemetry.addLine("Turret must face robot-forward and robot must be at the start pose now.");
        telemetry.addData("Start pose", startPose());
        telemetry.update();

        waitForStart();

        leftDropper.setPosition(DROPPER_POSITION);
        rightDropper.setPosition(DROPPER_POSITION);

        long lastLoopNanos = System.nanoTime();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            localizer.update();
            Pose pose = localizer.pose();

            // ---- controls ----
            if (gamepad1.a && !lastA) turret.setEnabled(!turret.isEnabled());
            lastA = gamepad1.a;
            if (gamepad1.dpad_left) localizer.setPose(startPose());

            // ---- turret ----
            turret.update(pose, localizer.velocity().omega);

            // ---- drive (copied from Tele.java) ----
            double f = gamepad1.left_stick_y;
            double r = -gamepad1.right_stick_x;
            double s = -gamepad1.left_stick_x;
            double fLP = f + r + s, bLP = f + r - s, fRP = f - r - s, bRP = f - r + s;
            double maxN = Math.max(1, Math.max(Math.abs(fLP), Math.max(Math.abs(bLP),
                    Math.max(Math.abs(fRP), Math.abs(bRP)))));
            fL.setPower(fLP / maxN * DRIVE_MAX_SPEED);
            bL.setPower(bLP / maxN * DRIVE_MAX_SPEED);
            fR.setPower(fRP / maxN * DRIVE_MAX_SPEED);
            bR.setPower(bRP / maxN * DRIVE_MAX_SPEED);

            long now = System.nanoTime();
            double loopMs = (now - lastLoopNanos) / 1e6;
            lastLoopNanos = now;

            // ---- telemetry (numeric values can be graphed in Dashboard) ----
            telemetry.addData("Auto-aim", turret.isEnabled() ? "ON (A to toggle)" : "OFF (A to toggle)");
            telemetry.addData("Target hive", turret.getCurrentTarget());
            telemetry.addData("On target", turret.isOnTarget());
            telemetry.addData("robotX", pose.x());
            telemetry.addData("robotY", pose.y());
            telemetry.addData("robotHeadingDeg", Math.toDegrees(pose.heading()));
            telemetry.addData("turretAngleDeg", Math.toDegrees(turret.getAngle()));
            telemetry.addData("turretTargetDeg", Math.toDegrees(turret.getTargetAngle()));
            telemetry.addData("turretErrorDeg", Math.toDegrees(turret.getError()));
            telemetry.addData("turretVelocityDegPerSec", Math.toDegrees(turret.getVelocity()));
            telemetry.addData("turretPower", turret.getLastPower());
            telemetry.addData("turretTicks", turret.getTicks());
            telemetry.addData("loopMs", loopMs);
            telemetry.update();
        }
        turret.stop();
    }
}
