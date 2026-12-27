package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@Autonomous(name = "BioBuzz Autonomous Test", group = "BioBuzz")
public class BioBuzzMotorTest extends LinearOpMode {

    // Must exactly match the active robot configuration.
    private static final String LEFT_NAME = "leftDrive";
    private static final String RIGHT_NAME = "rightDrive";
    private static final String LAUNCHER_NAME = "launcher";
    private static final String INTAKE_NAME = "intake";
    private static final String FEEDER_NAME = "feeder";

    // Initial commissioning values, not calibrated competition settings.
    private static final double DRIVE_POWER = 0.50;
    private static final double LAUNCHER_POWER = 0.85;
    private static final double INTAKE_POWER = 0.75;
    private static final double FEEDER_POWER = 0.75;
    private static final double DEADZONE = 0.08;

    private DcMotor leftMotor;
    private DcMotor rightMotor;
    private DcMotor launcherMotor;
    private DcMotor intakeMotor;
    private CRServo feederServo;

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            // Initialize each device immediately after mapping it.
            leftMotor = hardwareMap.get(DcMotor.class, LEFT_NAME);
            configureMotor(
                    leftMotor,
                    DcMotorSimple.Direction.REVERSE,
                    DcMotor.ZeroPowerBehavior.BRAKE);

            rightMotor = hardwareMap.get(DcMotor.class, RIGHT_NAME);
            configureMotor(
                    rightMotor,
                    DcMotorSimple.Direction.FORWARD,
                    DcMotor.ZeroPowerBehavior.BRAKE);

            launcherMotor = hardwareMap.get(DcMotor.class, LAUNCHER_NAME);
            configureMotor(
                    launcherMotor,
                    DcMotorSimple.Direction.FORWARD,
                    DcMotor.ZeroPowerBehavior.FLOAT);

            intakeMotor = hardwareMap.get(DcMotor.class, INTAKE_NAME);
            configureMotor(
                    intakeMotor,
                    DcMotorSimple.Direction.FORWARD,
                    DcMotor.ZeroPowerBehavior.BRAKE);

            feederServo = hardwareMap.get(CRServo.class, FEEDER_NAME);
            feederServo.setPower(0);
            feederServo.setDirection(DcMotorSimple.Direction.FORWARD);

            telemetry.addData("Status", "Ready — all outputs zero");
            telemetry.addLine("Gamepad 1: hold A to enable movement");
            telemetry.addLine("Left stick Y = drive; right stick X = turn");
            telemetry.addLine("RB/LB = intake forward/reverse");
            telemetry.addLine("RT/LT = launcher forward/reverse");
            telemetry.addLine("D-pad UP/DOWN = feeder forward/reverse");
            telemetry.addLine("B = latched stop; restart OpMode to reset");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            // One-ball test: keep the robot stationary.
            leftMotor.setPower(0);
            rightMotor.setPower(0);

            // Spin up the launcher before moving the ball.
            launcherMotor.setPower(LAUNCHER_POWER);
            telemetry.addData("Status", "Launcher spinning up");
            telemetry.update();
            // sleep(50000);

            // Run the intake and feeder briefly to move one ball into the launcher.
            intakeMotor.setPower(INTAKE_POWER);
            feederServo.setPower(FEEDER_POWER);
            telemetry.addData("Status", "Feeding one ball");
            telemetry.update();
            sleep(20000);

            // Stop feeding but leave the launcher running briefly to complete the shot.
            intakeMotor.setPower(0);
            feederServo.setPower(0);
            telemetry.addData("Status", "Completing launch");
            telemetry.update();
            sleep(2000);

            // Stop every output when the one-ball test is complete.
            stopAll();
            telemetry.addData("Status", "Autonomous test complete");
            telemetry.update();
            sleep(3000);
        } finally {
            stopAll();
        }
    }

    private void configureMotor(
            DcMotor motor,
            DcMotorSimple.Direction direction,
            DcMotor.ZeroPowerBehavior zeroPowerBehavior) {

        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(zeroPowerBehavior);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private double deadband(double value) {
        if (Math.abs(value) <= DEADZONE) {
            return 0;
        }

        return Math.copySign(
                (Math.abs(value) - DEADZONE) / (1.0 - DEADZONE),
                value);
    }

    private double buttonPower(
            boolean forward, boolean reverse, double power) {

        // Neither pressed or both pressed = stop.
        if (forward == reverse) {
            return 0;
        }
        return forward ? power : -power;
    }

    private void stopAll() {
        if (leftMotor != null) leftMotor.setPower(0);
        if (rightMotor != null) rightMotor.setPower(0);
        if (launcherMotor != null) launcherMotor.setPower(0);
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (feederServo != null) feederServo.setPower(0);
    }
}
