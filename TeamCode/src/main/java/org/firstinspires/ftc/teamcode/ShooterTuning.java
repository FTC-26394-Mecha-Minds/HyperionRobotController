package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
 * Builds the distance -> RPM table for ShooterControl, with turret auto-aim running.
 *
 * SETUP: turret facing forward, robot at Tele's start pose (Tele.START_X/Y/HEADING_DEG), then INIT.
 *
 * Procedure:
 *   1. MANUAL mode. Drive to a spot, note "distance (in)".
 *   2. Adjust the target RPM until shots consistently score. Wait for "READY" before each shot.
 *   3. Write the distance and RPM into DIST_n / RPM_n (Dashboard -> ShooterControl, then copy into code).
 *   4. Repeat at 4-6 distances covering where you shoot from.
 *   5. Switch to TABLE mode and drive around: RPM should now follow distance automatically.
 *
 * Controls (gamepad1):
 *   sticks          - drive
 *   right_bumper    - shooter on / off
 *   left_bumper     - cycle MANUAL / TABLE / OPEN LOOP mode
 *                     (OPEN LOOP: dpad sets raw power +/-0.1, +/-0.025; shows the RPM it reaches)
 *   dpad_up/down    - manual target RPM +/- 100
 *   dpad_right/left - manual target RPM +/- 25
 *   A (hold)        - intake        X / B - stopper open / closed
 *   Y               - toggle turret auto-aim
 *   back            - reset robot pose to the start pose
 *   start           - set kV = suggested kV (while spinning steadily)
 */
@TeleOp(name = "Shooter Tuning", group = "Test")
public class ShooterTuning extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Driver Station gets short readable lines; Dashboard gets graphable numbers (see end of loop).
        FtcDashboard dashboard = FtcDashboard.getInstance();

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(startPose());
        TurretAim turret = new TurretAim(hardwareMap, "turret");
        ShooterControl shooter = new ShooterControl(hardwareMap); // "shooterBottom" + "shooterTop"

        DcMotor fL = hardwareMap.dcMotor.get("fL");
        DcMotor bL = hardwareMap.dcMotor.get("bL");
        DcMotor fR = hardwareMap.dcMotor.get("fR");
        DcMotor bR = hardwareMap.dcMotor.get("bR");
        fR.setDirection(DcMotor.Direction.REVERSE);
        bR.setDirection(DcMotor.Direction.REVERSE);
        DcMotor intake = hardwareMap.dcMotor.get("intake");
        Servo stopper = hardwareMap.get(Servo.class, "stopper");

        // 0 = MANUAL RPM, 1 = TABLE (RPM from distance), 2 = OPEN LOOP (raw power, diagnostic)
        int mode = 0;
        double openPower = 0.5;
        double manualRpm = 3000;
        boolean lastStart = false;
        String kvMessage = "";
        boolean lastRB = false, lastLB = false, lastY = false;
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;

        telemetry.addLine("Turret must face forward and robot must be at the start pose now.");
        telemetry.addData("Start pose", startPose());
        telemetry.update();

        waitForStart();
        stopper.setPosition(0.5);

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            localizer.update();
            Pose pose = localizer.pose();

            // ---- buttons (edge-triggered) ----
            if (gamepad1.right_bumper && !lastRB) shooter.setEnabled(!shooter.isEnabled());
            if (gamepad1.left_bumper && !lastLB) mode = (mode + 1) % 3;
            if (gamepad1.y && !lastY) turret.setEnabled(!turret.isEnabled());
            if (mode == 2) {
                if (gamepad1.dpad_up && !lastUp) openPower += 0.1;
                if (gamepad1.dpad_down && !lastDown) openPower -= 0.1;
                if (gamepad1.dpad_right && !lastRight) openPower += 0.025;
                if (gamepad1.dpad_left && !lastLeft) openPower -= 0.025;
                openPower = Math.max(0, Math.min(1, openPower));
            } else {
                if (gamepad1.dpad_up && !lastUp) manualRpm += 100;
                if (gamepad1.dpad_down && !lastDown) manualRpm -= 100;
                if (gamepad1.dpad_right && !lastRight) manualRpm += 25;
                if (gamepad1.dpad_left && !lastLeft) manualRpm -= 25;
            }
            manualRpm = Math.max(0, Math.min(ShooterControl.MOTOR_FREE_RPM, manualRpm));
            lastRB = gamepad1.right_bumper; lastLB = gamepad1.left_bumper; lastY = gamepad1.y;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right; lastLeft = gamepad1.dpad_left;
            if (gamepad1.back) localizer.setPose(startPose());
            if (gamepad1.start && !lastStart) {
                kvMessage = shooter.applySuggestedKV()
                        ? String.format("kV set to %.7f - copy into ShooterControl.java", ShooterControl.kV)
                        : "Not applied: spin up and wait until RPM is steady within 100 of target";
            }
            lastStart = gamepad1.start;

            // ---- turret + shooter ----
            turret.update(pose, localizer.velocity().omega);
            double distance = turret.getDistanceToTarget();
            if (mode == 1) shooter.setTargetFromDistance(distance);
            else shooter.setTargetRpm(manualRpm);
            shooter.setOpenLoopPower(mode == 2 ? openPower : Double.NaN);
            shooter.update();

            // ---- feeding ----
            intake.setPower(gamepad1.a ? 1 : 0);
            if (gamepad1.x) stopper.setPosition(0.5);
            else if (gamepad1.b) stopper.setPosition(0.2);

            // ---- drive ----
            double f = gamepad1.left_stick_y;
            double r = -gamepad1.right_stick_x;
            double s = -gamepad1.left_stick_x;
            double fLP = f + r + s, bLP = f + r - s, fRP = f - r - s, bRP = f - r + s;
            double maxN = Math.max(1, Math.max(Math.abs(fLP), Math.max(Math.abs(bLP),
                    Math.max(Math.abs(fRP), Math.abs(bRP)))));
            double speed = 0.8;
            fL.setPower(fLP / maxN * speed);
            bL.setPower(bLP / maxN * speed);
            fR.setPower(fRP / maxN * speed);
            bR.setPower(bRP / maxN * speed);

            // ---- telemetry: short and readable on the Driver Station ----
            String modeName = mode == 0 ? "MANUAL" : mode == 1 ? "TABLE" : "OPEN LOOP";
            telemetry.addLine(String.format("Shooter %s (RB)  |  %s (LB)  |  %s",
                    shooter.isEnabled() ? "ON" : "OFF", modeName,
                    ShooterControl.USE_BANG_BANG ? "bang-bang" : "PIDF"));
            telemetry.addLine(shooter.isReady() ? ">>> READY <<<" : "not ready");
            if (shooter.isSaturated()) {
                telemetry.addLine("!! full power and still below target: lower the RPM !!");
            }
            telemetry.addLine(String.format("RPM   target %.0f  |  bottom %.0f  |  top %.0f",
                    shooter.getTargetRpm(), shooter.bottom.getMeasuredRpm(), shooter.top.getMeasuredRpm()));
            telemetry.addLine(String.format("Dist  %.1f in  ->  table says %.0f RPM",
                    distance, ShooterControl.rpmForDistance(distance)));
            if (mode == 2) {
                telemetry.addLine(String.format("Open-loop power %.3f (dpad)  |  %.2f V", openPower, shooter.getVoltage()));
                telemetry.addLine(String.format("kV %.7f  |  suggested %.7f (START)",
                        ShooterControl.kV, shooter.getSuggestedKV()));
            } else {
                telemetry.addLine(String.format("Power bottom %.2f  |  top %.2f  |  %.2f V",
                        shooter.bottom.getLastPower(), shooter.top.getLastPower(), shooter.getVoltage()));
            }
            if (!kvMessage.isEmpty()) telemetry.addLine(kvMessage);
            telemetry.update();

            // ---- numbers for Dashboard graphs (not shown on the Driver Station) ----
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("bottomTargetRpm", shooter.bottom.getTargetRpm());
            packet.put("bottomRpm", shooter.bottom.getMeasuredRpm());
            packet.put("topTargetRpm", shooter.top.getTargetRpm());
            packet.put("topRpm", shooter.top.getMeasuredRpm());
            packet.put("bottomPower", shooter.bottom.getLastPower());
            packet.put("topPower", shooter.top.getLastPower());
            packet.put("distanceIn", distance);
            packet.put("batteryVoltage", shooter.getVoltage());
            if (!ShooterControl.USE_BANG_BANG) {
                packet.put("bottomIntegralPower", shooter.bottom.getIntegralPower());
                packet.put("topIntegralPower", shooter.top.getIntegralPower());
            }
            dashboard.sendTelemetryPacket(packet);
        }
        shooter.stop();
        turret.stop();
    }

    /** Same start pose as the match TeleOp, so tuning distances match match distances. */
    private static Pose startPose() {
        return new Pose(Tele.START_X, Tele.START_Y, Math.toRadians(Tele.START_HEADING_DEG));
    }
}
