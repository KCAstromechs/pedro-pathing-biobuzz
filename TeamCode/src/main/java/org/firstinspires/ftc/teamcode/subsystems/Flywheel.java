package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.sun.tools.javac.tree.DCTree;

import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.teamcode.math.TurretLocation;
//import org.firstinspires.ftc.teamcode.math.WaveLength;
import org.firstinspires.ftc.teamcode.robot.Robot;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

/**
 * All velocities are in encoder ticks/sec (MOST LIKELY... whatever their unit is, the unit is at least consistent)
 */
@Config
public class Flywheel {

    public static class FlywheelParams {
        public double kP = 0.0064; // TODO Tune
        public double kF = 0.00043859649; // TODO Tune via calculation
        public int velocityTolerance = 20;
        public double shootingVelocity = 1100; // TODO will need to remove this to add velocity calc from robot pos
        public double idleVelocity = 700;
        public double reverseVelocity = -700;
        public double offVelocity = 0;

        public double maxVelocity = 2000; // TODO will need to tune
        private double targetVelocity = offVelocity;
    }

    // TODO tune speed table AFTER PID TUNING
    public static final double[][] SPEED_TABLE = {
            {1.0, 1500.0},
            {2.0, 2200.0},
            {3.0, 3100.0},
            {4.0, 4000.0}
    };

    private Mode mode = Mode.OFF;

    public static FlywheelParams params = new FlywheelParams();

    public static boolean override = false;
    private final DcMotorEx flywheelMotor;
    private final Telemetry telemetry;
    private final Drivetrain drivetrain; // used for calculating velocity from robot pose
    private double distFromTarget = 0; // from drivetrain (this is placeholder variable)

    public Flywheel(Robot robot) {
        flywheelMotor = robot.hardwareMap.get(DcMotorEx.class, "flywheel");
//        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD); // TODO confirm direction

//        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(params.kP, 0, 0, params.kF);
//        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        telemetry = robot.telemetry;
        drivetrain = robot.drivetrain;
        telemetry.addLine("Flywheel Initialization Complete");
    }

    public void setShootingVelocity(double shootingVelocity) {
        params.shootingVelocity = shootingVelocity;
    }

    public void setTargetVelocity(double targetVelocity) {
        params.targetVelocity = targetVelocity;
    }

    /**
     * Return flywheel velocity in ticks per second
     * @return
     */
    private double getVelocity() {
        return flywheelMotor.getVelocity();
    }

    /**
     * Return flywheel power between (-1.0, 1.0)
     * @return
     */
    private double getPower() { return flywheelMotor.getPower(); }

    /**
     * Return whether flywheel is at shooting velocity with `params.velocityTolerance`
     * @return
     */
    public boolean atTarget() {
        return Math.abs(params.targetVelocity - getVelocity()) <= params.velocityTolerance && params.targetVelocity== params.shootingVelocity;
    }

    public Command on() {
        return instant(() -> mode = Mode.ON).requiring(flywheelMotor);
    }

    public Command off() {
        return instant(() -> mode = Mode.OFF).requiring(flywheelMotor);
    }

    public Command idle() {
        return instant(() -> mode = Mode.IDLE).requiring(flywheelMotor);
    }
    public Command reverse() {
        return instant(() -> mode = Mode.REVERSE).requiring(flywheelMotor);
    }

    public boolean isOn() {
        return mode == Mode.ON;
    }

    public boolean isOff() {
        return mode == Mode.OFF;
    }

    public boolean isIdle() {
        return mode == Mode.IDLE;
    }

    public boolean isReverse() {
        return mode == Mode.REVERSE;
    }

    public Command periodic() {
        return infinite(() -> {

            switch (mode) {
                case ON:
                    setTargetVelocity(params.shootingVelocity);
                case OFF:
                    setTargetVelocity(params.offVelocity);
                case IDLE:
                    setTargetVelocity(params.idleVelocity);
                case REVERSE:
                    setTargetVelocity(params.reverseVelocity);
            }

            updatePower();

            telemetry.addLine("-----Flywheel Telemetry:");
            telemetry.addData("kP: ", params.kP);
            telemetry.addData("kF: ", params.kF);
            telemetry.addData("Flywheel Velocity (ticks per sec)", getVelocity());
            telemetry.addData("Flywheel Target (ticks per sec)", params.targetVelocity);
            telemetry.addData("Flywheel Power", flywheelMotor.getPower());
        });
    }

    public double pidCalc() {
        double pidCalc = (params.kF * params.targetVelocity) + (params.kP * (params.targetVelocity - flywheelMotor.getVelocity()));
        return (Math.max(0, Math.min(1, pidCalc))); //clamp power 0-1
    }

    /**
     * Sets desired flyWheel velocity to `params.targetVelocity`
     */
    public void updatePower() { flywheelMotor.setPower(pidCalc()); }

    public double calcTargetSpeed(double distanceUnits) { // TODO units tbd
        if (Double.isNaN(distanceUnits) || Double.isInfinite(distanceUnits)) {
            return 0.0;
        }

        // Like python's bisect_right: find the first distance strictly above the input
        int low = 0;
        int high = SPEED_TABLE.length;

        while (low < high) {
            int mid = low + (high - low) / 2;
            if (distanceUnits < SPEED_TABLE[mid][0]) {
                high = mid;
            } else {
                low = mid + 1;
            }
        }

        int i = Math.max(0, Math.min(low - 1, SPEED_TABLE.length -2));
        double[] start = SPEED_TABLE[i];
        double[] end = SPEED_TABLE[i+1];

        double fraction = (distanceUnits - start[0] / (end[0] - start[0]));
        double velocity = start[1] + fraction * (end[1] - start[1]);

        return Math.max(0.0, Math.min(velocity, params.maxVelocity));
    }

    enum Mode {
        ON,
        OFF,
        IDLE,
        REVERSE;
    }
}