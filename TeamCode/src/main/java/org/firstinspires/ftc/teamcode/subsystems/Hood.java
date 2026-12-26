package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.PoseCalc;

@Config
public class Hood {
    private Mode mode = Mode.OFF;

    public static final double[][] POSITION_TABLE = {
            {30.0, 0.1},
            {45.0, 0.2},
            {55.0, 0.3},
            {70.0, 0.35}
    };
    public static double minPosition = 0.1; // TODO tune positions (this is shooting down/forward)
    public static double maxPosition = 0.35; // TODO tune positions (this is shooting up)
    private static double targetPosition = minPosition;
    private final Servo hoodServo;
    private final Telemetry telemetry;
    private final PoseCalc poseCalc;

    public Hood(Robot robot) {
        hoodServo = robot.hardwareMap.get(Servo.class, "hood");
        telemetry = robot.telemetry;
        poseCalc = robot.poseCalc;
        telemetry.addLine("Hood Initialization Complete");
    }

    public Command off() {
        return instant(() -> mode = Mode.OFF).requiring(hoodServo);
    }

    public Command startAdjusting() {
        return instant(() -> mode = Mode.ADJUSTING).requiring(hoodServo);
    }

    public Command toggle() {
        return conditional(() -> mode == Mode.OFF, startAdjusting(), off());
    }

    public boolean isOff() {
        return (mode == Mode.OFF);
    }

    public boolean isAdjusting() {
        return (mode == Mode.ADJUSTING);
    }

    public Command periodic() {
        return infinite(() -> {
            switch (mode) {
                case OFF:
                    double lastSetPos = hoodServo.getPosition();
                    hoodServo.setPosition(lastSetPos);
                    break;
                case ADJUSTING:
                    hoodServo.setPosition(calcTargetPosition(poseCalc.getDistanceToTarget()));
                    break;
            }

            telemetry.addLine("-----Hood Telemetry:");
            telemetry.addData("Is adjusting", isAdjusting());
        });
    }

    public double calcTargetPosition(double distanceInches) { // TODO units tbd
        if (Double.isNaN(distanceInches) || Double.isInfinite(distanceInches)) {
            return 0.0;
        }

        // Like python's bisect_right: find the first distance strictly above the input
        int low = 0;
        int high = POSITION_TABLE.length;

        while (low < high) {
            int mid = low + (high - low) / 2;
            if (distanceInches < POSITION_TABLE[mid][0]) {
                high = mid;
            } else {
                low = mid + 1;
            }
        }

        int i = Math.max(0, Math.min(low - 1, POSITION_TABLE.length -2));
        double[] start = POSITION_TABLE[i];
        double[] end = POSITION_TABLE[i+1];

        double fraction = (distanceInches - start[0] / (end[0] - start[0]));
        double position = start[1] + fraction * (end[1] - start[1]);

        return Math.max(0.0, Math.min(position, maxPosition));
    }

    enum Mode {
        OFF,
        ADJUSTING
    }
}