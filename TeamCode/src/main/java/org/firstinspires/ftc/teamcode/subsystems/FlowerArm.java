package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Robot;

@Config
public class FlowerArm {
    private Mode mode = Mode.RETRACTED;
    public static double retractPosition = 0.1; // TODO tune positions
    public static double halfwayPosition = 0.35; // TODO tune positions
    public static double extendedPosition = 0.6; // TODO tune positions
    private final Servo flowerServo;
    private final Telemetry telemetry;

    public FlowerArm(Robot robot) {
        flowerServo = robot.hardwareMap.get(Servo.class, "blocker");
        telemetry = robot.telemetry;
    }

    public Command retract() {
        return instant(() -> mode = Mode.RETRACTED).requiring(flowerServo);
    }

    public Command halfway() {
        return instant(() -> mode = Mode.HALFWAY).requiring(flowerServo);
    }

    public Command toggle() {
        return instant(() -> {
            switch (mode) {
                case RETRACTED:
                    mode = Mode.HALFWAY;
                    break;
                case HALFWAY:
                    mode = Mode.EXTENDED;
                    break;
                case EXTENDED:
                    mode = Mode.RETRACTED;
                    break;
            }
        });
    }

    public boolean isRetracted() {
        return (mode == Mode.RETRACTED);
    }

    public boolean isHalfway() {
        return (mode == Mode.HALFWAY);
    }

    public boolean isExtended() {
        return (mode == Mode.EXTENDED);
    }

    public Command periodic() {
        return infinite(() -> {
            switch (mode) {
                case RETRACTED:
                    flowerServo.setPosition(retractPosition);
                    break;
                case HALFWAY:
                    flowerServo.setPosition(halfwayPosition);
                    break;
                case EXTENDED:
                    flowerServo.setPosition(extendedPosition);
                    break;
            }

            telemetry.addLine("-----Blocker Telemetry:");
            telemetry.addData("State", mode);
        });
    }

    enum Mode {
        EXTENDED,
        HALFWAY,
        RETRACTED,
    }
}