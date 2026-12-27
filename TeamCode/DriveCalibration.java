package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Phase 3 calibration: drive a known distance and turn a known angle.
 *
 * Uses RobotHardware exactly as it is:
 * Uses RobotHardware exactly as it is:
 *  - Distances use RobotHardware.TICKS_PER_INCH * RobotHardware.DRIVE_CALIBRATION.
 *  - Left/right in telemetry come from getLeftTicks() / getRightTicks(), which report by
 *    PHYSICAL side (the motor fields are cross-named; RobotHardware handles that).
 *  - Front = intake side, so +inches drives toward the intake.
 *
 * Put the robot on the field tiles with room to drive 48 in toward the intake.
 * gamepad1:
 *   A -> drive FORWARD 48 in
 *   B -> drive BACKWARD 48 in (returns to start)
 *   X -> turn to +90 deg (left) using the IMU
 *   Y -> turn back to 0 deg
 *   dpad down -> reset drive encoders and heading
 *
 * After pressing A, measure how far the robot actually went, then set in RobotHardware:
 *   DRIVE_CALIBRATION = current DRIVE_CALIBRATION * (48 / actual inches)
 * Example: went 46 in with DRIVE_CALIBRATION 1.0 -> 1.0 * 48 / 46 = 1.043
 */
//@TeleOp(name = "Drive Calibration", group = "Test")
public class DriveCalibration extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime timer = new ElapsedTime();

    static final double TEST_DISTANCE_IN = 48;
    static final double DRIVE_POWER = 0.25;      // slow = less wheel slip = more repeatable
    static final double DRIVE_TIMEOUT_SEC = 6.0;
    static final double TURN_MAX_POWER = 0.5;
    static final double TURN_MIN_POWER = 0.12;  // enough to overcome friction
    static final double TURN_KP = 0.02;         // power per degree of error
    static final double HEADING_TOLERANCE = 1.5;
    static final double TURN_TIMEOUT_SEC = 4.0;

    private String lastResult = "none yet";

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        telemetry.addLine("Drive Calibration ready.");
        telemetry.addLine("A=fwd 48  B=back 48  X=turn 90  Y=turn 0  dpad down=reset");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                driveInches(TEST_DISTANCE_IN, DRIVE_POWER, DRIVE_TIMEOUT_SEC);
            } else if (gamepad1.b) {
                driveInches(-TEST_DISTANCE_IN, DRIVE_POWER, DRIVE_TIMEOUT_SEC);
            } else if (gamepad1.x) {
                turnToHeading(90, TURN_TIMEOUT_SEC);
            } else if (gamepad1.y) {
                turnToHeading(0, TURN_TIMEOUT_SEC);
            } else if (gamepad1.dpad_down) {
                robot.resetDriveEncoders();
                robot.resetHeading();
                lastResult = "encoders and heading reset";
                sleep(300);
            }

            telemetry.addLine("A=fwd 48  B=back 48  X=turn 90  Y=turn 0  dpad down=reset");
            telemetry.addData("Ticks per inch (code x calibration)", "%.2f",
                    RobotHardware.TICKS_PER_INCH * RobotHardware.DRIVE_CALIBRATION);
            telemetry.addData("Left / Right ticks (physical)", "%d / %d",
                    robot.getLeftTicks(), robot.getRightTicks());
            telemetry.addData("Heading (deg)", "%.1f", robot.getHeading());
            telemetry.addData("Last move", lastResult);
            telemetry.update();
        }
        robot.stopAll();
    }

    /** Drives straight using encoders. Positive inches = toward the intake (front). */
    private void driveInches(double inches, double power, double timeoutSec) {
        int ticks = (int) Math.round(inches * RobotHardware.TICKS_PER_INCH * RobotHardware.DRIVE_CALIBRATION);
        int startLeft = robot.getLeftTicks();
        int startRight = robot.getRightTicks();

        // Both drive motors get the same tick offset, so field naming doesn't matter here.
        DcMotorEx[] drive = {robot.rightDrive, robot.leftDrive};
        for (DcMotorEx m : drive) {
            m.setTargetPosition(m.getCurrentPosition() + ticks);
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        for (DcMotorEx m : drive) m.setPower(Math.abs(power));

        timer.reset();
        while (opModeIsActive() && timer.seconds() < timeoutSec
                || robot.rightDrive.isBusy() && robot.leftDrive.isBusy()) {
            telemetry.addData("Driving", "%.0f in (target %d ticks)", inches, ticks);
            telemetry.addData("Left / Right moved", "%d / %d",
                    robot.getLeftTicks() - startLeft, robot.getRightTicks() - startRight);
            telemetry.update();
        }
        boolean timedOut = timer.seconds() >= timeoutSec;

        robot.stopDrive();
        for (DcMotorEx m : drive) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lastResult = String.format("drive %.0f in: target %d, L moved %d, R moved %d%s",
                inches, ticks,
                robot.getLeftTicks() - startLeft,
                robot.getRightTicks() - startRight,
                timedOut ? " (TIMED OUT)" : "");
        sleep(300);
    }

    /** Turns to an absolute heading using the IMU. Positive = left (counter-clockwise). */
    private void turnToHeading(double targetDeg, double timeoutSec) {
        timer.reset();
        int settled = 0;
        while (opModeIsActive() && timer.seconds() < timeoutSec && settled < 5) {
            double error = normalize(targetDeg - robot.getHeading());
            if (Math.abs(error) < HEADING_TOLERANCE) {
                settled++;
                robot.stopDrive();
            } else {
                settled = 0;
                double p = Range.clip(error * TURN_KP, -TURN_MAX_POWER, TURN_MAX_POWER);
                if (Math.abs(p) < TURN_MIN_POWER) p = Math.signum(p) * TURN_MIN_POWER;
                // arcadeDrive: turn + = clockwise. Heading: + = counter-clockwise. Hence the minus.
                // If the robot spins and never stops, remove the minus sign.
                robot.arcadeDrive(0, -p);
            }
            telemetry.addData("Turning to", "%.0f", targetDeg);
            telemetry.addData("Heading / error", "%.1f / %.1f", robot.getHeading(), error);
            telemetry.update();
        }
        robot.stopDrive();
        lastResult = String.format("turn to %.0f: ended at %.1f deg%s", targetDeg, robot.getHeading(),
                timer.seconds() >= timeoutSec ? " (TIMED OUT)" : "");
        sleep(300);
    }

    private double normalize(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}
