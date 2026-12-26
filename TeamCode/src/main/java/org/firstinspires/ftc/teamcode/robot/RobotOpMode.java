package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.ivy.Scheduler.schedule;

public abstract class RobotOpMode extends OpMode {
    protected Robot robot;

    @Override
    public void init() {
        Scheduler.reset();
        robot = new Robot(this);

        // Only schedule the non-moving subsystems during init
        schedule(
                robot.drivetrain.periodic(),
//                robot.turret.periodic(),
//                robot.tapeSensor.periodic(),
                robot.flywheel.periodic(),
                robot.intake.periodic(),
                robot.progression.periodic(),
                robot.blocker.periodic(),
                robot.aprilTagWebcam.periodic()
        );
    }

    @Override
    public void init_loop() {
        Scheduler.execute();
        if (robot.telemetry != null) {
            robot.telemetry.update();
        }
    }

    @Override
    public void loop() {
        // update utils too
        robot.poseCalc.update(robot.drivetrain.getPose());
        Scheduler.execute();
        robot.telemetry.update();
    }
}