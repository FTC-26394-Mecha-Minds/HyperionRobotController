package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Drives straight forward from the start into the loading zone to park. */
@Autonomous(name = "ParkAuto", group = "Autonomous")
public class ParkAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Heading 270 = robot front facing down the field (-Y), toward the field center from y=133.
    private final Pose start = poseFactory.of(14, 133, 270);
    private final Pose park = poseFactory.of(14, 120, 270);

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        PoseStorage.clear();   // drop any pose from an earlier run until this auto records its own

        waitForStart();
        schedule(follow(follower, parkPath()));

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // Hand the final pose to TeleOp (this auto never moves the turret, so it stays robot-forward).
            PoseStorage.save(follower.pose(), Double.NaN);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }

    public Path parkPath() {
        return Paths.line(start, park).constant(park);
    }
}
