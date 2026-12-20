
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
    private final Pose toHiveLeft1Control1 = poseFactory.of(16.3235, 96.177, 0);
    private final Pose toFlowerRight = poseFactory.of(11.2263, 46.5112, 180);
    private final Pose toFlowerRightControl1 = poseFactory.of(33.8509, 109.7984, 0);
    private final Pose toHiveLeft2Control1 = poseFactory.of(33.85, 109.8, 0);
    private final Pose toFlowerLeft = poseFactory.of(47.081, 128.2124, 90);
    private final Pose toParkLeft = poseFactory.of(11.8551, 122.5197, 180);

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

    public Command intakeMS(double milliseconds) {
        return sequential(
                robot.intake.on(),
                waitMs(milliseconds),
                robot.intake.off()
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
                follow(follower, toHiveRight()),
                shoot()

        );
    }

    public Command chainB() {
        return sequential(
                follow(follower, toHiveLeft1()),
                shoot(),
                follow(follower, toFlowerRight()),
                intakeMS(3000),
                follow(follower, toHiveLeft2()),
                shoot(),
                follow(follower, toFlowerLeft()),
                follow(follower, toHiveLeft3()),
                robot.aprilTagWebcam.scanForAprilTag("RED SCORING", 5000),
                chooseRouteB12()
        );
    }

    public Command chainB1() {
        return sequential(
                shoot(),
                follow(follower, toParkLeft())
        );
    }

    public Command chainB2() {
        return sequential(
                follow(follower, toParkLeft())
        );
    }

    public Command chooseRouteAB() {
        return conditional(
                () -> robot.aprilTagWebcam.sawDesiredClusterInLastScan(), chainA(), chainB() // run either chainB1 or chainB2 based on camera
        );
    }

    public Command chooseRouteB12() {
        return conditional(
                () -> robot.aprilTagWebcam.sawDesiredClusterInLastScan(), chainB1(), chainB2() // run either chainA or chainB based on camera
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential( // TODO Add commands here
                initialChain(),
                robot.aprilTagWebcam.scanForAprilTag("RED AUDIENCE", 500),
                chooseRouteAB()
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

    public Path toHiveLeft1() {
        return Paths.curve(checkTags, toHiveLeft1Control1, toHiveLeft).linear(checkTags, toHiveLeft);
    }

    public Path toHiveLeft2() {
        return Paths.curve(toHiveLeft, toHiveLeft2Control1, toFlowerLeft).linear(toHiveLeft, toFlowerLeft);
    }

    public Path toHiveLeft3() {
        return Paths.line(toFlowerLeft, toHiveLeft).constant(toHiveLeft);
    }

    public Path toFlowerLeft() {
        return Paths.line(toHiveLeft, toFlowerLeft).constant(toFlowerLeft).constant(toHiveLeft);
    }

    public Path toFlowerRight() {
        return Paths.curve(toHiveLeft, toFlowerRightControl1, toFlowerRight).linear(toHiveLeft, toFlowerRight);
    }

    public Path toParkLeft() {
        return Paths.line(toHiveLeft, toParkLeft).linear(toHiveLeft, toParkLeft);
    }
}
