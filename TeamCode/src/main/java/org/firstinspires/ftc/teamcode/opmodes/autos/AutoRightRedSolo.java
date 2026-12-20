
package org.firstinspires.ftc.teamcode.opmodes.autos;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.commands.ShootCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

@Autonomous(name = "AutoRightRedSolo", group = "Autonomous", preselectTeleOp = "KitBotMove")
public class AutoRightRedSolo extends RobotOpMode {

    boolean cameraLogic = true; // placeholder

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    //initial path
    private final Pose start = poseFactory.of(58.9118, 8.75, 270);
    private final Pose toGarden = poseFactory.of(8, 12.734, 270);
    private final Pose toGardenControl1 = poseFactory.of(56.438, 16.0442, 0);
    private final Pose eatGardenStart = poseFactory.of(8, 12.734, 270);
    private final Pose eatGarden = poseFactory.of(8, 8.6815, 270);
    private final Pose backUpStart = poseFactory.of(8, 8.6815, 270);
    private final Pose backUp = poseFactory.of(13.7794, 12.2375, 270);
    private final Pose checkTags = poseFactory.of(13.78, 12.24, 225);

    //path A
    private final Pose toHiveRight = poseFactory.of(56, 16, 270);

    //path B
    private final Pose toHiveLeft = poseFactory.of(57.7688, 125.0729, 90);
    private final Pose toHiveLeftControl1 = poseFactory.of(16.3235, 96.177, 0);

    public Command shoot() {
        return sequential(
                parallel(
                        robot.intake.on(),
                        ShootCommands.startShoot(robot),
                        sequential(
                                waitMs(5000),
                                robot.kicker.on() // force shoot for the last three seconds
                        )
                ).raceWith(waitMs(8000)),
                robot.intake.off(),
                ShootCommands.stopShoot(robot),
                robot.kicker.off()
        );
    }

    public Command initialChain() {
        return sequential(
                shoot(),
                follow(follower, toGarden()).raceWith(waitMs(3000)),
                robot.intake.on(),
                follow(follower, eatGarden()).raceWith(waitMs(3000)),
                robot.intake.off(),
                follow(follower, backUp()),
                follow(follower, checkTags())
        );
    }

    public Command chainA() {
        return sequential(
                follow(follower, toHiveRight())
        );
    }

    public Command chainB() {
        return sequential(
                follow(follower, toHiveLeft())
        );
    }

    public Command chooseRoute() {
        return conditional(
                () -> robot.aprilTagWebcam.sawDesiredClusterInLastScan(), chainA(), chainB() // run either chainA or chainB based on camera
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential( // TODO Add commands here
                initialChain(),
                robot.aprilTagWebcam.scanForAprilTag("RED AUDIENCE", 5000),
                chooseRoute()
        );
    }

    @Override
    public void init() {
        super.init();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        autoRoutine().schedule();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());

        if (follower.currentPath() != null) {
            telemetry.addData(
                    "Current path distance remaining",
                    follower.distanceToEndpoint()
            );
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();
    }

    public Path toGarden() {
        return Paths.curve(start, toGardenControl1, toGarden).linear(start, toGarden);
    }

    public Path eatGarden() {
        return Paths.line(eatGardenStart, eatGarden).linear(eatGardenStart, eatGarden);
    }

    public Path backUp() {
        return Paths.line(backUpStart, backUp).linear(backUpStart, backUp);
    }

    public Path checkTags() {
        return Paths.line(backUp, checkTags).constant(checkTags);
    }

    public Path toHiveRight() {
        return Paths.line(checkTags, toHiveRight).linear(checkTags, toHiveRight);
    }

    public Path toHiveLeft() {
        return Paths.curve(checkTags, toHiveLeftControl1, toHiveLeft).linear(checkTags, toHiveLeft);
    }
}
