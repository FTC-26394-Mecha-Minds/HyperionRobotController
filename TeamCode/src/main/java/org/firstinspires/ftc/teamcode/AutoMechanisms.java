package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * All non-drivetrain hardware from the TeleOp, packaged for autonomous use with Pedro + Ivy.
 * (The drivetrain and Pinpoint are owned by the Follower.)
 *
 *   intake            - DcMotorEx "intake"
 *   shooter flywheel  - ShooterControl on "shooterBottom" + "shooterTop" (RPM from distance to the hive)
 *   turret            - TurretAim on "turret" (auto-aims at the hive using the follower's pose)
 *   stopper           - Servo "stopper"
 *   left/rightDropper - Servos "leftDropper" / "rightDropper"
 *   left/rightLight   - Servos "leftLight" / "rightLight"
 *
 * Usage in an auto:
 *   mech = new AutoMechanisms(hardwareMap);        // in init (turret must face robot-forward!)
 *   mech.initPositions();                          // after waitForStart()
 *   mech.update(follower);                         // every loop, after follower.update()
 *   sequential(follow(...), mech.shootingSequence(), ...)   // commands below
 *
 * Turret auto-aim is on for the whole OpMode (TurretAim starts enabled and update() runs every loop).
 */
@Config
public class AutoMechanisms {

    // Servo positions (same values as Tele).
    public static double STOPPER_OPEN = 0.5;
    public static double STOPPER_CLOSED = 0.2;
    public static double DROPPER_DOWN = 0.5; // was 0.5 (further down)
    public static double DROPPER_UP = 0.2;
    public static double LIGHT_POSITION = 0.279;
    /** Light position while shooting (green). */
    public static double LIGHT_SHOOTING = 0.5;

    /** How long shooting runs in shootingSequence() (and after path 3 in the autos). Tune on the robot. */
    public static double SHOOT_TIME_MS = 2500;
    /** Max time to wait for the flywheels to reach speed before feeding anyway. */
    public static double SPINUP_TIMEOUT_MS = 2000;

    public final DcMotorEx intake;
    public final Servo leftLight, rightLight, leftDropper, rightDropper, stopper;
    public final TurretAim turret;
    public final ShooterControl shooter;

    public AutoMechanisms(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        leftLight = hardwareMap.get(Servo.class, "leftLight");
        rightLight = hardwareMap.get(Servo.class, "rightLight");
        leftDropper = hardwareMap.get(Servo.class, "leftDropper");
        rightDropper = hardwareMap.get(Servo.class, "rightDropper");
        stopper = hardwareMap.get(Servo.class, "stopper");

        rightDropper.setDirection(Servo.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Zeroes the turret encoder: turret must point straight at the robot's front at INIT.
        turret = new TurretAim(hardwareMap, "turret");

        // Two-motor flywheel speed control (directions from ShooterControl.BOTTOM_/TOP_REVERSED).
        shooter = new ShooterControl(hardwareMap); // "shooterBottom" + "shooterTop"
        shooter.setEnabled(false);
    }

    /** Starting servo positions (same as Tele). Call right after waitForStart(). */
    public void initPositions() {
        leftDropper.setPosition(DROPPER_UP);
        rightDropper.setPosition(DROPPER_UP);
        stopper.setPosition(STOPPER_CLOSED);
        leftLight.setPosition(LIGHT_POSITION);
        rightLight.setPosition(LIGHT_POSITION);
    }

    /** Call every loop after follower.update(): runs turret auto-aim and the flywheel controller. */
    public void update(Follower follower) {
        Pose pose = follower.pose();
        turret.update(pose, follower.velocity().omega);
        shooter.setTargetFromDistance(turret.getDistanceToTarget());
        shooter.update();
    }

    public void stop() {
        turret.stop();
        shooter.stop();
        intake.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Target hive", turret.getCurrentTarget());
        telemetry.addData("Turret on target", turret.isOnTarget());
        telemetry.addData("turretAngleDeg", Math.toDegrees(turret.getAngle()));
        telemetry.addData("turretTargetDeg", Math.toDegrees(turret.getTargetAngle()));
        telemetry.addData("Distance to hive", turret.getDistanceToTarget());
        telemetry.addData("Shooter on", shooter.isEnabled());
        telemetry.addData("Shooter target RPM", shooter.getTargetRpm());
        telemetry.addData("Shooter RPM", shooter.getMeasuredRpm());
        telemetry.addData("Shooter ready", shooter.isReady());
    }

    // ======================= Ivy commands =======================

    public Command intakeOn()       { return instant(() -> intake.setPower(1)); }
    public Command intakeOff()      { return instant(() -> intake.setPower(0)); }

    public Command stopperOpen()    { return instant(() -> stopper.setPosition(STOPPER_OPEN)); }
    public Command stopperClose()   { return instant(() -> stopper.setPosition(STOPPER_CLOSED)); }

    public Command droppersDown() {
        return instant(() -> {
            leftDropper.setPosition(DROPPER_DOWN);
            rightDropper.setPosition(DROPPER_DOWN);
        });
    }

    public Command droppersUp() {
        return instant(() -> {
            leftDropper.setPosition(DROPPER_UP);
            rightDropper.setPosition(DROPPER_UP);
        });
    }

    // ---- Shooting ----
    // The flywheel RPM follows the distance to the hive every loop (update()); these just turn it on/off.

    /** Spin the flywheels up to the distance-based RPM. */
    public Command fire()       { return instant(() -> shooter.setEnabled(true)); }
    /** Turn the flywheels off (they coast down). */
    public Command ceaseFire()  { return instant(() -> shooter.setEnabled(false)); }

    public Command lightsShooting() { return setLights(LIGHT_SHOOTING); }
    public Command lightsNormal()   { return setLights(LIGHT_POSITION); }

    private Command setLights(double position) {
        return instant(() -> {
            leftLight.setPosition(position);
            rightLight.setPosition(position);
        });
    }

    /** Wait until both flywheels are at speed, or SPINUP_TIMEOUT_MS passes (so auto never gets stuck). */
    public Command waitForShooterReady() {
        return race(waitUntil(shooter::isReady), waitMs(SPINUP_TIMEOUT_MS));
    }

    /**
     * Lights green, spin up, wait for READY, then open the stopper so balls feed.
     * Stays that way until stopShooting().
     */
    public Command startShooting() {
        return sequential(lightsShooting(), fire(), waitForShooterReady(), stopperOpen());
    }

    /** Stop shooting, close the stopper, lights back to normal. Does not touch the intake. */
    public Command stopShooting() {
        return sequential(ceaseFire(), stopperClose(), lightsNormal());
    }

    /**
     * One complete shot, usable in auto and tele-op: spin up, wait for READY, stopper opens, shooting runs for SHOOT_TIME_MS,
     * shooting stops, stopper closes. The intake must be running to feed (this doesn't change it).
     * In tele-op: schedule(mech.shootingSequence()) on a button press and call Scheduler.execute() each loop.
     */
    public Command shootingSequence() {
        return sequential(
                startShooting(),
                waitMs(SHOOT_TIME_MS),
                stopShooting()
        );
    }
}
