package org.firstinspires.ftc.teamcode;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Main TeleOp: turret auto-aim + distance-based shooter + shooting-zone lights. Everything on gamepad1.
 *
 * SETUP: if no autonomous ran since the app started, point the turret straight forward and place the
 * robot at the start pose before pressing INIT. After an auto, don't move anything: TeleOp continues
 * from the auto's final pose and turret angle.
 *
 * Controls (gamepad1):
 *   left stick      - drive / strafe
 *   right stick X   - turn
 *   A               - intake on/off (toggle)
 *   B (hold)        - intake reverse (while held; released -> back to A's on/off state)
 *   X               - stopper open/closed (toggle)
 *   left bumper     - pollen droppers up/down (toggle)
 *   right bumper    - shooter on/off (toggle; flywheel RPM follows distance to the hive)
 *   dpad_up         - shooting sequence: intake + shooter on, wait SPINUP_MS (2 s), stopper opens;
 *                     after SHOOT_SEQUENCE_MS (2.5 s) shooter off + stopper closed (intake keeps running)
 *   Y               - turret auto-aim on/off
 *   left/right trigger - (aim OFF only) turn the turret left / right manually, no soft limits
 *   dpad_left (hold 0.5 s) - reset robot pose to the start pose (re-sync if odometry drifts)
 *   start           - re-zero the turret: "the turret is pointing straight forward right now"
 *                     (turn aim off with Y, turn the turret to forward with the triggers, press, turn aim on)
 *
 * Lights: BLUE = in a shooting zone, RED otherwise.
 *
 * Tunable live in FTC Dashboard (192.168.43.1:8080/dash): "Tele", "TurretAim", "ShooterControl".
 */
@Config
@TeleOp(name = "TeleOp")
public class Tele extends LinearOpMode {

    // Start pose in Pedro field coordinates. Heading 90 deg = robot front facing up the field (+Y).
    public static double START_X = 58;
    public static double START_Y = 7;
    public static double START_HEADING_DEG = 90;

    public static double DRIVE_MAX_SPEED = 1;

    /** Max turret power for manual control with the triggers (aim off only). */
    public static double MANUAL_TURRET_POWER = 0.3;

    /** How long dpad_left must be held to reset the robot pose to the start pose. */
    public static double POSE_RESET_HOLD_MS = 500;

    /** dpad_up shooting sequence: spin-up time before the stopper opens. */
    public static double SPINUP_MS = 2000;
    /** dpad_up shooting sequence: how long the shooter runs with the stopper open. */
    public static double SHOOT_SEQUENCE_MS = 2500;
    public static double INTAKE_POWER = 1.0;

    // Servo positions.
    public static double STOPPER_OPEN = 0.5;
    public static double STOPPER_CLOSED = 0.2;
    public static double DROPPER_DOWN = 0.5; // was 0.5 (further down)
    public static double DROPPER_UP = 0.2;

    // goBILDA RGB indicator light positions.
    public static double LIGHT_NORMAL = 0.279;        // red
    public static double LIGHT_SHOOTING_ZONE = 0.611; // blue

    // Shooting zones (inches, Pedro field coordinates, robot center).
    // In a zone = within ZONE_FROM_BACK_WALL of either back wall (y = 0 or y = FIELD_SIZE)
    //         AND at least ZONE_FROM_SIDE_WALL away from the side wall farther from the hives.
    public static double FIELD_SIZE = 144;
    public static double ZONE_FROM_BACK_WALL = 36;  // 1.5 mats
    public static double ZONE_FROM_SIDE_WALL = 36;  // 1.5 mats

    private DcMotor fL, bL, fR, bR;
    private DcMotorEx intake;
    private Servo leftLight, rightLight, rightDropper, leftDropper, stopper;
    private TurretAim turret;
    private ShooterControl shooter;
    private PinpointLocalizer localizer;

    /** After an auto: if the live reading differs from the auto's last save by more than this, trust the save. */
    public static double HANDOFF_MAX_POSE_DIFF_IN = 24;
    public static double HANDOFF_MAX_TURRET_DIFF_DEG = 30;

    private static Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    /**
     * Same Pinpoint settings as Constants.localizerConfig, but the Pinpoint is NOT reset at init.
     * The Pinpoint keeps tracking on its own between OpModes, so after an auto (even a force stop while
     * the robot was still rolling) its position is more accurate than the auto's last saved pose.
     */
    private static PinpointConfig keepPositionConfig() {
        PinpointConfig src = Constants.localizerConfig;
        return new PinpointConfig(c -> {
            c.name.set(src.name.get());
            c.podType.set(src.podType.get());
            c.ticksPerUnit.set(src.ticksPerUnit.get());
            c.encoderResolutionUnit.set(src.encoderResolutionUnit.get());
            c.xPodOffset.set(src.xPodOffset.get());
            c.yPodOffset.set(src.yPodOffset.get());
            c.xPodDirection.set(src.xPodDirection.get());
            c.yPodDirection.set(src.yPodDirection.get());
            c.globalDistanceUnit.set(src.globalDistanceUnit.get());
            c.offsetUnits.set(src.offsetUnits.get());
            c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
        });
    }

    /**
     * True when the robot is near either back wall AND at least ZONE_FROM_SIDE_WALL away from the side
     * wall far from the hives. The far side wall is picked from the target hive's X:
     * hive on the low-X half -> far wall is x = FIELD_SIZE.
     */
    static boolean inShootingZone(Pose pose, double hiveX) {
        boolean nearBackWall = pose.y() <= ZONE_FROM_BACK_WALL || pose.y() >= FIELD_SIZE - ZONE_FROM_BACK_WALL;
        boolean farWallIsHighX = hiveX < FIELD_SIZE / 2;
        boolean awayFromFarSideWall = farWallIsHighX
                ? pose.x() <= FIELD_SIZE - ZONE_FROM_SIDE_WALL
                : pose.x() >= ZONE_FROM_SIDE_WALL;
        return nearBackWall && awayFromFarSideWall;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        // Telemetry goes to both the Driver Station and FTC Dashboard.
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Bulk reads: one read per hub per loop instead of one per encoder call.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        fL = hardwareMap.dcMotor.get("fL");
        bL = hardwareMap.dcMotor.get("bL");
        fR = hardwareMap.dcMotor.get("fR");
        bR = hardwareMap.dcMotor.get("bR");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        leftLight = hardwareMap.get(Servo.class, "leftLight");
        rightLight = hardwareMap.get(Servo.class, "rightLight");
        leftDropper = hardwareMap.get(Servo.class, "leftDropper");
        rightDropper = hardwareMap.get(Servo.class, "rightDropper");
        stopper = hardwareMap.get(Servo.class, "stopper");

        // ---- Continue from where the autonomous ended, if one ran since the app started ----
        // The Pinpoint and the turret's encoder both keep counting between OpModes, so after an auto we
        // KEEP their live values (correct even if the robot/turret moved after the auto's last loop, e.g.
        // a force stop mid-path). The auto's saved values are only a fallback if the live ones look wrong.
        boolean fromAuto = PoseStorage.hasPose();
        boolean turretFromAuto = fromAuto && PoseStorage.hasTurretAngle();

        localizer = new PinpointLocalizer(hardwareMap,
                fromAuto ? keepPositionConfig() : Constants.localizerConfig);
        // Turret: keep the encoder count the auto zeroed; otherwise zero it (turret must face forward now).
        turret = new TurretAim(hardwareMap, "turret", !turretFromAuto);
        // Two-motor flywheel ("shooterBottom" + "shooterTop"), directions set in ShooterControl.
        shooter = new ShooterControl(hardwareMap);

        String handoffNote = "";
        if (fromAuto) {
            localizer.update();
            Pose live = localizer.pose();
            Pose saved = PoseStorage.getPose();
            double diff = Math.hypot(live.x() - saved.x(), live.y() - saved.y());
            if (diff > HANDOFF_MAX_POSE_DIFF_IN) {
                localizer.setPose(saved);   // Pinpoint was probably reset/power-cycled: use the auto's save
                handoffNote += String.format("Pose: Pinpoint off by %.0f in, using auto's saved pose. ", diff);
            } else {
                handoffNote += String.format("Pose: live Pinpoint (%.1f in from auto's last save). ", diff);
            }
        } else {
            localizer.setPose(startPose());
        }
        if (turretFromAuto) {
            double liveDeg = Math.toDegrees(turret.getAngle());
            double savedDeg = Math.toDegrees(PoseStorage.getTurretAngle());
            if (Math.abs(liveDeg - savedDeg) > HANDOFF_MAX_TURRET_DIFF_DEG) {
                turret.setCurrentAngle(PoseStorage.getTurretAngle());
                handoffNote += String.format("Turret: encoder off by %.0f deg, using auto's saved angle.", liveDeg - savedDeg);
            } else {
                handoffNote += String.format("Turret: live encoder (%.1f deg from auto's save).", liveDeg - savedDeg);
            }
        }

        fL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        fR.setDirection(DcMotor.Direction.REVERSE);
        bR.setDirection(DcMotor.Direction.REVERSE);
        rightDropper.setDirection(Servo.Direction.REVERSE);

        boolean lastY = false, lastRB = false, lastLB = false, lastA = false, lastX = false, lastUp = false;
        boolean intakeOn = false;
        boolean stopperOpen = false;
        boolean droppersDown = false;
        boolean sequenceRunning = false;
        boolean lastStart = false;
        long dpadLeftSinceMs = 0, poseResetAtMs = 0;
        boolean poseResetDone = false;
        long turretZeroedAtMs = 0;
        long sequenceStartMs = 0;
        boolean sequenceStopperOpened = false;

        if (fromAuto) {
            telemetry.addLine("Continuing from the last autonomous - don't move the robot.");
            telemetry.addData("Pose", localizer.pose());
            telemetry.addLine(handoffNote);
        } else {
            telemetry.addLine("No auto pose: robot must be at the start pose now.");
            telemetry.addData("Start pose", startPose());
        }
        if (turretFromAuto) {
            telemetry.addData("Turret angle (deg)", Math.toDegrees(turret.getAngle()));
        } else {
            telemetry.addLine("Turret must face robot-forward now.");
        }
        telemetry.update();

        waitForStart();
        // Used once: a later TeleOp run without an auto in between starts from the fixed start pose.
        PoseStorage.clear();

        // Initial Positions
        leftDropper.setPosition(DROPPER_UP);
        rightDropper.setPosition(DROPPER_UP);
        stopper.setPosition(STOPPER_CLOSED);

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            // ---- odometry + turret auto-aim ----
            localizer.update();
            Pose pose = localizer.pose();

            if (gamepad1.y && !lastY) turret.setEnabled(!turret.isEnabled());
            lastY = gamepad1.y;
            // dpad_left must be held POSE_RESET_HOLD_MS to reset (prevents accidental resets); fires once per hold.
            if (gamepad1.dpad_left) {
                if (dpadLeftSinceMs == 0) dpadLeftSinceMs = System.currentTimeMillis();
                if (!poseResetDone && System.currentTimeMillis() - dpadLeftSinceMs >= POSE_RESET_HOLD_MS) {
                    localizer.setPose(startPose());
                    pose = localizer.pose();
                    poseResetDone = true;
                    poseResetAtMs = System.currentTimeMillis();
                }
            } else {
                dpadLeftSinceMs = 0;
                poseResetDone = false;
            }
            if (gamepad1.start && !lastStart) {
                turret.setCurrentAngle(0);   // current physical turret position = straight forward
                turretZeroedAtMs = System.currentTimeMillis();
            }
            lastStart = gamepad1.start;

            // Aim off (Y): triggers turn the turret by hand-control. Left trigger = left (CCW), right = right.
            turret.setManualPower((gamepad1.left_trigger - gamepad1.right_trigger) * MANUAL_TURRET_POWER);
            turret.update(pose, localizer.velocity().omega);

            // ---- toggles (on press, not hold) ----
            if (gamepad1.right_bumper && !lastRB) shooter.setEnabled(!shooter.isEnabled());
            if (gamepad1.a && !lastA) intakeOn = !intakeOn;
            if (gamepad1.x && !lastX) stopperOpen = !stopperOpen;
            if (gamepad1.left_bumper && !lastLB) droppersDown = !droppersDown;

            // ---- dpad_up: shooting sequence ----
            long nowMs = System.currentTimeMillis();
            // shooter + intake on -> after SPINUP_MS stopper opens -> after SHOOT_SEQUENCE_MS more,
            // shooter off + stopper closed (intake keeps running).
            if (gamepad1.dpad_up && !lastUp) {
                intakeOn = true;             // run the intake if it isn't already
                stopperOpen = false;         // keep balls back while the flywheels spin up
                shooter.setEnabled(true);
                sequenceRunning = true;
                sequenceStopperOpened = false;
                sequenceStartMs = nowMs;
            }
            long sequenceElapsedMs = nowMs - sequenceStartMs;
            if (sequenceRunning && !sequenceStopperOpened && sequenceElapsedMs >= SPINUP_MS) {
                stopperOpen = true;
                sequenceStopperOpened = true;
            }
            if (sequenceRunning && sequenceElapsedMs >= SPINUP_MS + SHOOT_SEQUENCE_MS) {
                shooter.setEnabled(false);
                stopperOpen = false;
                sequenceRunning = false;     // intake keeps running
            }

            lastRB = gamepad1.right_bumper;
            lastA = gamepad1.a;
            lastX = gamepad1.x;
            lastLB = gamepad1.left_bumper;
            lastUp = gamepad1.dpad_up;

            // ---- shooter: RPM follows distance to the hive ----
            double distance = turret.getDistanceToTarget();
            shooter.setTargetFromDistance(distance);
            shooter.update();

            // ---- lights: blue in a shooting zone ----
            double hiveX = turret.getCurrentTarget() == TurretAim.Hive.A ? TurretAim.HIVE_A_X : TurretAim.HIVE_B_X;
            boolean inZone = inShootingZone(pose, hiveX);
            double light = inZone ? LIGHT_SHOOTING_ZONE : LIGHT_NORMAL;
            leftLight.setPosition(light);
            rightLight.setPosition(light);

            // ---- stopper / droppers / intake ----
            stopper.setPosition(stopperOpen ? STOPPER_OPEN : STOPPER_CLOSED);
            double dropper = droppersDown ? DROPPER_DOWN : DROPPER_UP;
            leftDropper.setPosition(dropper);
            rightDropper.setPosition(dropper);
            // B held = reverse (overrides the toggle); otherwise A's on/off state.
            if (gamepad1.b) intake.setPower(-INTAKE_POWER);
            else intake.setPower(intakeOn ? INTAKE_POWER : 0);

            // ---- drive ----
            double f = gamepad1.left_stick_y;
            double r = -gamepad1.right_stick_x;
            double s = -gamepad1.left_stick_x;
            double fLeftPower = (f + r + s);
            double bLeftPower = (f + r - s);
            double fRightPower = (f - r - s);
            double bRightPower = (f - r + s);
            double maxN = Math.max(1, Math.max(Math.abs(fLeftPower), Math.max(Math.abs(bLeftPower),
                    Math.max(Math.abs(fRightPower), Math.abs(bRightPower)))));
            fL.setPower(fLeftPower / maxN * DRIVE_MAX_SPEED);
            bL.setPower(bLeftPower / maxN * DRIVE_MAX_SPEED);
            fR.setPower(fRightPower / maxN * DRIVE_MAX_SPEED);
            bR.setPower(bRightPower / maxN * DRIVE_MAX_SPEED);

            // ---- telemetry: most important first ----
            telemetry.addLine(String.format("Shooter %s (RB)  |  %s",
                    shooter.isEnabled() ? "ON" : "OFF",
                    shooter.isReady() ? ">>> READY <<<" : "not ready"));
            if (sequenceRunning) {
                telemetry.addLine(sequenceStopperOpened
                        ? String.format("SHOOTING  %.1f s left",
                                (SPINUP_MS + SHOOT_SEQUENCE_MS - sequenceElapsedMs) / 1000.0)
                        : String.format("SPINNING UP  %.1f s", (SPINUP_MS - sequenceElapsedMs) / 1000.0));
            }
            telemetry.addLine(inZone ? "IN SHOOTING ZONE (blue)" : "not in shooting zone");
            if (dpadLeftSinceMs > 0 && !poseResetDone) {
                telemetry.addLine("Hold dpad_left to reset pose...");
            }
            if (poseResetAtMs > 0 && nowMs - poseResetAtMs < 2000) {
                telemetry.addLine("Pose reset to the start pose");
            }
            if (turretZeroedAtMs > 0 && nowMs - turretZeroedAtMs < 2000) {
                telemetry.addLine("Turret re-zeroed: current position = forward");
            }
            telemetry.addLine(String.format("Intake %s (A/B)  |  stopper %s (X)  |  droppers %s (LB)",
                    gamepad1.b ? "REVERSE" : intakeOn ? "ON" : "OFF",
                    stopperOpen ? "OPEN" : "closed", droppersDown ? "DOWN" : "up"));
            if (shooter.isSaturated()) {
                telemetry.addLine("!! shooter at full power and still below target !!");
            }
            telemetry.addLine(String.format("RPM   target %.0f  |  bottom %.0f  |  top %.0f",
                    shooter.getTargetRpm(), shooter.bottom.getMeasuredRpm(), shooter.top.getMeasuredRpm()));
            if (turret.isEnabled()) {
                telemetry.addLine(String.format("Aim ON (Y)  |  hive %s  |  %.1f in  |  %s",
                        turret.getCurrentTarget(), distance,
                        turret.isOnTarget() ? "on target" : String.format("off %.1f deg", Math.toDegrees(turret.getError()))));
            } else {
                telemetry.addLine(String.format("Aim OFF (Y)  |  triggers turn turret  |  turret reads %.0f deg",
                        Math.toDegrees(turret.getAngle())));
            }
            telemetry.addLine(String.format("Pose  x %.1f  y %.1f  heading %.0f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.update();
        }
        shooter.stop();
        turret.stop();
    }
}
