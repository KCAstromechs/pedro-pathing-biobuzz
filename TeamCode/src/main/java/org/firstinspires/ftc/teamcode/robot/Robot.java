package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
//import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.PoseCalc;

public class Robot {
    public final HardwareMap hardwareMap;
    public final Telemetry telemetry;
    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Flywheel flywheel;
    public final Progression progression;
    public final Blocker blocker;
    public final FlowerArm flowerArm;
    public final Hood hood;
    public final AprilTagWebcam aprilTagWebcam;
    public final PoseCalc poseCalc;

    public Robot(OpMode opMode) {
        hardwareMap = opMode.hardwareMap;
        telemetry = new MultipleTelemetry(
                opMode.telemetry,
                FtcDashboard.getInstance().getTelemetry()
//                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        // Create subsystems
        drivetrain = new Drivetrain(this);
        intake = new Intake(this);
        flywheel = new Flywheel(this);
        progression = new Progression(this);
        blocker = new Blocker(this);
        flowerArm = new FlowerArm(this);
        hood = new Hood(this);
        // TODO add turret
        aprilTagWebcam = new AprilTagWebcam(this);

        // Create Utils
        poseCalc = new PoseCalc();
    }
}