package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

//@Autonomous(name = "BioBuzz Autonomous Sensor", group = "Competition")
public class AutonomousModeSensor extends LinearOpMode {
    private final RobotHardware robot = new RobotHardware();
    // DRIVE SETTINGS
    static final double DRIVE_POWER = 0.35;
    static final double MIN_DRIVE_POWER = 0.12;
    static final double HEADING_KP = 0.02;
    static final double SLOWDOWN_IN = 6.0;

    static final double TARGET_RPM = 2600.0;
    static final double MIN_RPM = 2500.0;
    static final double SPINUP_RPM = 2550.0;
    static final double TICKS_PER_REV = 28.0;
    static final int TARGET_COUNT = 4;
    static final double TIMEOUT_SEC = 20.0;
    static final double DEFAULT_THRESHOLD_CM = 5.0;
    static final double HYSTERESIS_CM = 0.3;

    static final double FEEDER_LEAD_SEC = 0.20;
    static final double INTAKE_PULSE_SEC = 0.30;
    static final double INTAKE_REST_SEC = 0.45;
    static final double CLEAR_SEC = 0.60;
    static final double FINAL_CLEAR_SEC = 10.0;

    @Override
    public void runOpMode() {
        RevColorSensorV3 sensor = hardwareMap.get(RevColorSensorV3.class, "pollenSensor");
        robot.init(hardwareMap);
        double threshold = DEFAULT_THRESHOLD_CM;
        boolean lastUp = false, lastDown = false;
        int count = 0;
        String result = "Stopped";
        long samples = 0;
        int entries = 0;
        double minDistance = Double.POSITIVE_INFINITY;
        double maxDistance = Double.NEGATIVE_INFINITY;
        double sampleRate = 0;
        double rpm = 0;
        try {
            robot.stopAll();
            // Calibrate with motors off before START.
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.dpad_up && !lastUp) threshold = Math.min(15.0, threshold + 0.5);
                if (gamepad1.dpad_down && !lastDown) threshold = Math.max(1.0, threshold - 0.5);
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;
                double cm = sensor.getDistance(DistanceUnit.CM);
                telemetry.addData("Distance cm", "%.2f", cm);
                telemetry.addData("Threshold cm", "%.1f", threshold);
                telemetry.addLine("D-pad UP/DOWN: match working Pollen Tester threshold");
                telemetry.addLine("Load exactly four balls; clear drive and launch paths; START reverses then fires");
                telemetry.update();
                idle();
            }
            waitForStart();
            if (!opModeIsActive()) return;
            robot.resetHeading();
            telemetry.addLine("Driving backward 7 inches");
            telemetry.update();
            driveInches(-7.0, DRIVE_POWER, robot.getHeading(), 5.0);
            robot.stopDrive();
            if (!opModeIsActive()) return;
            robot.setFeeder(0);
            robot.setIntake(0);
            robot.setLauncherVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
            ElapsedTime timer = new ElapsedTime();
            ElapsedTime display = new ElapsedTime();
            boolean armed = false, present = false, feeding = false, intakeOn = false;
            double feederSince = 0, pulseSince = 0, nextPulse = 0, finalSince = -1;
            boolean finalClearing = false;
            ElapsedTime rpmTimer = new ElapsedTime();
            boolean spunUp = false;
            boolean firstRpm = true;
            while (opModeIsActive() && (finalClearing
                    ? timer.seconds() < finalSince + FINAL_CLEAR_SEC
                    : timer.seconds() < TIMEOUT_SEC)) {
                if (gamepad1.b) { result = "Manual abort"; break; }
                double cm = sensor.getDistance(DistanceUnit.CM);
                boolean valid = !Double.isNaN(cm) && !Double.isInfinite(cm) && cm >= 0;
                samples++;
                if (valid) {
                    minDistance = Math.min(minDistance, cm);
                    maxDistance = Math.max(maxDistance, cm);
                }
                sampleRate = samples / Math.max(0.001, timer.seconds());
                boolean clear = (valid && cm >= threshold + HYSTERESIS_CM)
                        || cm == Double.POSITIVE_INFINITY;
                if (clear) {
                    if (armed && present) {
                        if (count < TARGET_COUNT) count++;
                        nextPulse = timer.seconds() + CLEAR_SEC;
                    }
                    present = false;
                    armed = true;
                } else if (valid && cm <= threshold) {
                    // A preloaded ball can occupy the sensor before the first clear reading.
                    armed = true;
                    if (!present) entries++;
                    present = true;
                }
                double now = timer.seconds();
                if (count >= TARGET_COUNT && !finalClearing) {
                    finalClearing = true;
                    finalSince = now;
                }
                if (finalClearing && now - finalSince >= FINAL_CLEAR_SEC) {
                    result = "Four passages detected";
                    break;
                }
                if (firstRpm || rpmTimer.milliseconds() >= 50) {
                    rpm = robot.getLauncherVelocity() * 60.0 / TICKS_PER_REV;
                    rpmTimer.reset();
                    firstRpm = false;
                }
                // Initial spin-up, then allow normal speed dips between shots.
                if (rpm >= SPINUP_RPM) spunUp = true;
                boolean enable = finalClearing || (spunUp && rpm >= MIN_RPM);
                if (enable != feeding) {
                    robot.setFeeder(enable ? RobotHardware.FEEDER_POWER : 0);
                    feeding = enable;
                    if (enable) feederSince = now;
                }
                // Never push more pollen while a ball occupies the sensor.
                boolean canIntake = enable && !finalClearing && !present
                        && armed && clear && now >= nextPulse
                        && now - feederSince >= FEEDER_LEAD_SEC;
                if (intakeOn && (!canIntake || now - pulseSince >= INTAKE_PULSE_SEC)) {
                    robot.setIntake(0);
                    intakeOn = false;
                    nextPulse = Math.max(nextPulse, now + INTAKE_REST_SEC);
                } else if (!intakeOn && canIntake) {
                    robot.setIntake(RobotHardware.INTAKE_POWER);
                    intakeOn = true;
                    pulseSince = now;
                }
                // Limit display updates, not sensor polling.
                if (display.milliseconds() >= 250) {
                    telemetry.addData("Pollen count", "%d / %d", count, TARGET_COUNT);
                    telemetry.addData("RPM", "%.0f / %.0f", rpm, TARGET_RPM);
                    telemetry.addData("Distance cm", "%.2f", cm);
                    telemetry.addData("Threshold cm", "%.1f", threshold);
                    telemetry.addData("Sensor", present ? "BALL DETECTED" : armed ? "CLEAR / WAITING" : "CLEAR PATH TO ARM");
                    telemetry.addData("Feeding", feeding ? "ON" : !spunUp ? "WAITING FOR SPIN-UP" : "LOW RPM - RECOVERING");
                    telemetry.addData("Intake", intakeOn ? "PULSE ON" : "OFF / WAITING");
                    telemetry.addData("Final clearing", finalClearing);
                    if (finalClearing) telemetry.addData("Clear seconds remaining", "%.1f", Math.max(0, FINAL_CLEAR_SEC - (now - finalSince)));
                    telemetry.addData("Detection entries", entries);
                    telemetry.addData("Reads/sec", "%.1f", sampleRate);
                    telemetry.addData("Min / max finite cm", "%.2f / %.2f", minDistance, maxDistance);
                    telemetry.addData("Elapsed seconds", "%.1f", timer.seconds());
                    telemetry.addLine("B: abort | STOP: end test");
                    telemetry.update();
                    display.reset();
                }
            }
            if (finalClearing && timer.seconds() >= finalSince + FINAL_CLEAR_SEC
                    && opModeIsActive() && !result.equals("Manual abort")) {
                result = "Four passages detected";
            } else if (!finalClearing && timer.seconds() >= TIMEOUT_SEC
                    && !result.equals("Manual abort")) {
                result = "Safety timeout";
            }
        } finally {
            robot.stopAll();
            robot.retractPusher();
        }
        while (opModeIsActive()) {
            telemetry.addData("Result", result);
            telemetry.addData("Last RPM", "%.0f", rpm);
            telemetry.addData("Pollen count", "%d / %d", count, TARGET_COUNT);
            telemetry.addData("Detection entries", entries);
            telemetry.addData("Reads/sec", "%.1f", sampleRate);
            telemetry.addData("Min / max finite cm", "%.2f / %.2f", minDistance, maxDistance);
            telemetry.addData("Threshold / clear cm", "%.1f / %.1f", threshold, threshold + HYSTERESIS_CM);
            telemetry.addLine("All motors stopped. Autonomous sequence ended.");
            telemetry.update();
            idle();
        }
    }

    private void driveInches(
            double inches,
            double power,
            double heading,
            double timeoutSec) {

        robot.resetDriveEncoders();

        double effectiveTicksPerInch =
                RobotHardware.TICKS_PER_INCH
                        * RobotHardware.DRIVE_CALIBRATION;

        double targetTicks =
                Math.abs(inches) * effectiveTicksPerInch;

        double direction = Math.signum(inches);

        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()
                && timer.seconds() < timeoutSec) {

            double traveledTicks =
                    (Math.abs(robot.getLeftTicks())
                            + Math.abs(robot.getRightTicks())) / 2.0;

            double remainingTicks =
                    targetTicks - traveledTicks;

            if (remainingTicks <= 0) {
                break;
            }

            double remainingInches =
                    remainingTicks / effectiveTicksPerInch;

            double speed = Range.clip(
                    power * remainingInches / SLOWDOWN_IN,
                    MIN_DRIVE_POWER,
                    power
            );

            double error = heading - robot.getHeading();

            while (error > 180) {
                error -= 360;
            }

            while (error < -180) {
                error += 360;
            }

            double turn = -error * HEADING_KP;

            robot.arcadeDrive(direction * speed, turn);

            telemetry.addData("Driving", "%.1f / %.1f inches",
                    traveledTicks / effectiveTicksPerInch,
                    Math.abs(inches));

            telemetry.update();
            idle();
        }

        robot.stopDrive();
    }

}
