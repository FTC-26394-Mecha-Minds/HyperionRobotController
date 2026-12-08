package org.firstinspires.ftc.teamcode;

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

/**
 * Like FlowerOnlyAuto, but stays on the near side:
 *   preload shot -> first flower (push in, pick up pollen, back out) -> back to the start position ->
 *   shoot the flower's pollen into the near hive -> park in FlowerOnlyAuto's park spot.
 * No trip to the other side of the field, no second flower.
 */
@Config
@Autonomous(name = "SafetyFlowerAuto", group = "Autonomous")
public class
SafetyFlowerAuto extends LinearOpMode {

    /** Pause inside the flower between the push in and the back out. */
    public static double FLOWER_PAUSE_MS = 1500;

    /** Max time for the push into the first flower; if it isn't at the end by then, move on. */
    public static double PUSH_IN_TIMEOUT_MS = 3000;

    private Follower follower;
    private AutoMechanisms mech;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Same poses as FlowerOnlyAuto.
    private final Pose start = poseFactory.of(58.5, 8, 90);
    private final Pose path1 = poseFactory.of(22, 46.5, 180);
    private final Pose point2 = poseFactory.of(13, 46.5, 180);
    /** Where the robot backs out to after pushing into the flower on path 2. */
    private final Pose backOut = poseFactory.of(22, 46.5, 180);
    /** FlowerOnlyAuto's park spot. */
    private final Pose park = poseFactory.of(7.64, 95.9084, 0);

    /** Park route, leg 1 ends here: the flower back-out point, still facing up the field. */
    private final Pose parkVia = poseFactory.of(22, 46.5, 90);
    /** Park route, leg 2 control point: FlowerOnlyAuto's path 3 control point, along the left wall. */
    private final Pose parkControl = poseFactory.of(10, 90, 90);

    // Autonomous routine. Turret auto-aim runs the whole time (mech.update() in the loop).
    public Command autoRoutine() {
        return sequential(
                // Preload: intake on, shoot (spin up -> stopper open -> shoot -> stop -> stopper closed).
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

                // Back to the start position. Droppers come up, intake keeps running.
                parallel(
                        follow(follower, returnToStartPath()),
                        mech.droppersUp()
                ),

                // Shoot the flower's pollen into the near hive (intake still running).
                mech.startShooting(),
                waitMs(AutoMechanisms.SHOOT_TIME_MS),

                // Park while the stopper closes, shooter stops, intake stops, droppers stay up.
                mech.stopShooting(),
                mech.intakeOff(),
                follow(follower, parkLeg1()),
                follow(follower, parkLeg2())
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

    /** Path 1 in reverse: from the flower back-out point to the start position, turning back to 90 deg. */
    public Path returnToStartPath() {
        return Paths.line(backOut, start).linear(backOut, start);
    }

    /** Park leg 1: start -> flower back-out point (same line as path 1), keeping heading 90. */
    public Path parkLeg1() {
        return Paths.line(start, parkVia).constant(parkVia);
    }

    /** Park leg 2: along the left wall to FlowerOnlyAuto's park spot, turning to 0 deg. */
    public Path parkLeg2() {
        return Paths.curve(parkVia, parkControl, park).linear(parkVia, park);
    }
}
