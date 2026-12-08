package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Config
@Autonomous(name = "FlowerOnlyAuto", group = "Autonomous")
public class FlowerOnlyAuto extends LinearOpMode {

    /** How long to keep shooting after path 4 (pollen picked up on path 4) before parking. */
    public static double FINAL_SHOOT_MS = 1500;

    /** Pause inside the flower between the push in and the back out. */
    public static double FLOWER_PAUSE_MS = 1500;

    /** Max time for the push into the first flower; if it isn't at the end by then, move on. */
    public static double PUSH_IN_TIMEOUT_MS = 3000;

    /** Y where the robot shoots the first flower's pollen (close to the back wall), droppers up. */
    public static double SHOOT_Y = 125;
    /** Y the robot moves back to after that shot; droppers go down here, then path 4 continues. */
    public static double RETURN_Y = 119;
    /** X of the shooting/return points (same as path 4). */
    public static double SHOOT_X = 46;

    private Follower follower;
    private AutoMechanisms mech;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 8, 90);
    private final Pose path1 = poseFactory.of(22, 46.5, 180);
    private final Pose point2 = poseFactory.of(13, 46.5, 180);
    /** Where the robot backs out to after pushing into the flower on path 2. */
    private final Pose backOut = poseFactory.of(22, 46.5, 180);
    /**
     * Control point for the curve from the back out to the shooting side. Pulls the path toward the
     * left wall so it clears the hive structure. Lower x = wider curve.
     */
    private final Pose point3Control1 = poseFactory.of(10, 90, 90);
    // point3 (shooting spot) and the return point are built from SHOOT_X/SHOOT_Y/RETURN_Y, see shootPose()/returnPose().
    private final Pose point4 = poseFactory.of(46, 128, 90);   // second flower push-in
    private final Pose point5Start = poseFactory.of(46, 128, 90); // park starts where the push-in ends
    private final Pose point5 = poseFactory.of(7.64, 95.9084, 0);
    private final Pose point5Control1 = poseFactory.of(42.342, 105.448, 0);

    // Autonomous routine. Turret auto-aim runs the whole time (mech.update() in the loop).
    public Command autoRoutine() {
        return sequential(
                // Preload: intake on, shoot (stopper open -> shoot -> stop -> stopper closed).
                mech.intakeOn(),
                mech.shootingSequence(),

                // Path 1: droppers down, intake running, drive to the flower.
                mech.droppersDown(),
                follow(follower, path1()),

                // Path 2: push into the flower (droppers down, intake running).
                // Gives up after PUSH_IN_TIMEOUT_MS if it can't reach the end (e.g. blocked by the flower)
                // and continues with the sequence.
                race(follow(follower, path2()), waitMs(PUSH_IN_TIMEOUT_MS)),

                // Wait in the flower.
                waitMs(FLOWER_PAUSE_MS),

                // Back out of the flower.
                follow(follower, backOutPath()),

                // Path 3: to the other side of the field, close to the back wall (y = SHOOT_Y).
                // Droppers come up, intake keeps running.
                parallel(
                        follow(follower, path3()),
                        mech.droppersUp()
                ),

                // Shoot the first flower's pollen with the droppers still up (intake still running).
                mech.startShooting(),
                waitMs(AutoMechanisms.SHOOT_TIME_MS),

                // Move back to y = RETURN_Y (still shooting, stopper stays open), then droppers down.
                follow(follower, returnPath()),
                mech.droppersDown(),

                // Path 4: pick up pollen from the flower while still shooting (stopper stays open).
                follow(follower, path4()),
                waitMs(FINAL_SHOOT_MS),

                // Path 5: park while the stopper closes, shooter stops, intake stops, droppers come up.
                parallel(
                        follow(follower, path5()),
                        mech.stopShooting(),
                        mech.intakeOff(),
                        mech.droppersUp()
                )
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Bulk reads: one read per hub per loop (cleared at the top of every loop below).
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Intake, shooter, turret, stopper, droppers, lights.
        // TURRET MUST FACE ROBOT-FORWARD AT INIT (its encoder is zeroed here).
        mech = new AutoMechanisms(hardwareMap);

        telemetry.addLine("Turret must face robot-forward now.");
        telemetry.update();

        PoseStorage.clear();   // drop any pose from an earlier run until this auto records its own

        waitForStart();
        mech.initPositions();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            follower.update();
            mech.update(follower);   // turret auto-aim (always on) + flywheel control
            Scheduler.execute();

            // Hand the final pose and turret angle to TeleOp.
            PoseStorage.save(follower.pose(), mech.turret.getAngle());

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            mech.addTelemetry(telemetry);
            telemetry.update();
        }
        mech.stop();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path backOutPath() {
        return Paths.line(point2, backOut).constant(backOut);
    }

    private Pose shootPose()  { return poseFactory.of(SHOOT_X, SHOOT_Y, 90); }
    private Pose returnPose() { return poseFactory.of(SHOOT_X, RETURN_Y, 90); }

    public Path path3() {
        return Paths.curve(backOut, point3Control1, shootPose()).linear(backOut, shootPose());
    }

    /** From the shooting spot near the back wall back to RETURN_Y, heading unchanged. */
    public Path returnPath() {
        return Paths.line(shootPose(), returnPose()).constant(returnPose());
    }

    public Path path4() {
        return Paths.line(returnPose(), point4).constant(point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
}
