package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Robot;

import static com.pedropathing.ivy.commands.Commands.*;

@Config
public class Progression {
    private Mode mode = Mode.OFF;
    public static double onPower = 1;
    public static double offPower = 0;
    public static double reversePower = -1;

    private final DcMotorEx progressionMotor;

    private final Telemetry telemetry;

    public Progression(Robot robot) {
        progressionMotor = robot.hardwareMap.get(DcMotorEx.class, "progression");
        progressionMotor.setDirection(DcMotorSimple.Direction.FORWARD); // TODO tune direction
        telemetry = robot.telemetry;
        telemetry.addLine("Progression Initialization Complete");
    }

    public Command off() {
        return instant(() -> mode = Mode.OFF).requiring(progressionMotor);
    }

    public Command on() {
        return instant(() -> mode = Mode.ON).requiring(progressionMotor);
    }

    public Command reverse() {
        return instant(() -> mode = Mode.REVERSE).requiring(progressionMotor);
    }

    public void cycleMode() {
        switch (mode) {
            case ON:
                mode = Mode.OFF;
                break;
            case OFF:
                mode = Mode.REVERSE;
                break;
            case REVERSE:
                mode = Mode.ON;
        }
    }

    public boolean isOn() {
        return (mode == Mode.ON);
    }

    public boolean isOff() {
        return (mode == Mode.OFF);
    }

    public boolean isReverse() {
        return (mode == Mode.REVERSE);
    }

    public Command periodic() {
        return infinite(() -> {
            switch (mode) {
                case ON:
                    progressionMotor.setPower(onPower);
                    break;
                case OFF:
                    progressionMotor.setPower(offPower);
                    break;
                case REVERSE:
                    progressionMotor.setPower(reversePower);
                    break;
            }

            telemetry.addLine("-----Progression Telemetry:");
            telemetry.addData("Mode", mode.name());
        });
    }

    enum Mode {
        ON,
        OFF,
        REVERSE
    }
}