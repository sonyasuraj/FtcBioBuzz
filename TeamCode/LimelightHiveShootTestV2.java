package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

//@Autonomous(name="Limelight Hive Shoot Test V2`", group="Test")
public class LimelightHiveShootTestV2 extends LinearOpMode {
    private final RobotHardware robot = new RobotHardware();

    // Unchanged from the successful V2 aiming/launcher test.
    private static final double TARGET_RPM = 2700, MIN_RPM = 2600, TICKS = 28;
    private static final double AIM_OFFSET = 0, AIM_TOL = 1.0;
    private static final double TURN_SIGN = 1.0, MAX_TURN = 25;
    private static final double LOCK_SEC = 0.20, MAX_FRAME_AGE_MS = 150;
    private static final double RECOVERY_SEC = 0.75;
    private static final double MAX_TEST_SEC = 28;

    // Intake/feeder settings from our working AutoWCV16 preload routine.
    private static final int TARGET_COUNT = 3;
    private static final double FEEDER_LEAD_SEC = 0.20;
    private static final double INTAKE_PULSE_SEC = 0.40;
    private static final double INTAKE_REST_SEC = 0.50;
    private static final double SENSOR_THRESHOLD_CM = 6.0, HYSTERESIS_CM = 0.30;
    private static final double DEBOUNCE_SEC = 0.025;
    private static final double FINAL_CLEAR_SEC = 0.20;

    // A ball already in motion may clear the sensor just after a shot's
    // RPM dip disables the feeder. Never count a passage long after feed stops.
    private static final double PASSAGE_COAST_SEC = 0.35;
    private static final double MAX_ACTIVE_FEED_SEC = 7.0;

    private int group = 34;
    private Limelight3A ll;

    private static double wrap(double a) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(a)),
                                         Math.cos(Math.toRadians(a))));
    }

    // Counts debounced near-to-clear transitions, never pulses or steady
    // occupancy. These are feeder passages, not proof of a scored pollen.
    private static final class PassageCounter {
        int count = 0;
        boolean occupied = false, qualified = false;
        double nearSince = -1, clearSince = -1;

        boolean update(double cm, double now, boolean wasFeeding, double lastFeedAt) {
            boolean near = Double.isFinite(cm) && cm > 0 && cm <= SENSOR_THRESHOLD_CM;
            boolean clear = cm == Double.POSITIVE_INFINITY
                    || (Double.isFinite(cm) && cm >= SENSOR_THRESHOLD_CM + HYSTERESIS_CM);
            nearSince = near ? (nearSince < 0 ? now : nearSince) : -1;
            clearSince = clear ? (clearSince < 0 ? now : clearSince) : -1;

            boolean recentFeed = wasFeeding ||
                    (lastFeedAt >= 0 && now - lastFeedAt <= PASSAGE_COAST_SEC);
            if (!recentFeed) qualified = false;

            if (nearSince >= 0 && now - nearSince >= DEBOUNCE_SEC) {
                if (!occupied) { occupied = true; qualified = false; }
                if (wasFeeding) qualified = true;
            }
            if (clearSince >= 0 && now - clearSince >= DEBOUNCE_SEC && occupied) {
                boolean shot = qualified && recentFeed && count < TARGET_COUNT;
                occupied = false;
                qualified = false;
                if (shot) { count++; return true; }
            }
            return false;
        }
    }

    @Override public void runOpMode() {
        robot.init(hardwareMap);
        try {
            robot.stopAll();
            RevColorSensorV3 sensor = hardwareMap.get(RevColorSensorV3.class, "pollenSensor");
            ll = hardwareMap.get(Limelight3A.class, "limelight");
            ll.setPollRateHz(100);
            ll.pipelineSwitch(0);
            ll.start();

            // Same optional tag-group selection as V2. No manual launch arming.
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.x) group = 34;
                if (gamepad1.b) group = 38;
                if (gamepad1.dpad_left) group = 30;
                if (gamepad1.dpad_right) group = 42;
                telemetry.addData("Tag group", "%d-%d", group, group+3);
                telemetry.addLine("X:34 B:38 LEFT:30 RIGHT:42; verify actual HIVE IDs");
                telemetry.addLine("Preload 3 pollen. Automatic launch on START.");
                telemetry.addLine("Clear shooting area before START.");
                telemetry.update();
                sleep(30);
            }
            if (isStopRequested()) return;

            ElapsedTime clock = new ElapsedTime();
            PassageCounter counter = new PassageCounter();
            double startHeading = robot.getHeading();
            double lockSince = -1, missingSince = -1, nextFeed = 0;
            double feederSince = -1, pulseSince = -1, nextIntake = 0;
            double lastLoop = 0, lastFeedAt = -1, activeFeed = 0;
            double finalSince = -1, nextDisplay = 0;
            boolean seen = false, feeding = false, intakeOn = false;
            String result = "TIME LIMIT - launch count unverified";

            // Spin up during aiming, as in V2. Feed and intake stay OFF.
            robot.setLauncherVelocity(TARGET_RPM * TICKS / 60.0);

            while (opModeIsActive() && clock.seconds() < MAX_TEST_SEC) {
                double now = clock.seconds();
                if (feeding) {
                    activeFeed += Math.max(0, now - lastLoop);
                    lastFeedAt = now;
                }
                lastLoop = now;

                LLResult r = ll.getLatestResult();
                double min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
                int n = 0;
                int matchedMask = 0;
                String ids = "";
                if (r != null && r.isValid() && r.getStaleness() >= 0
                        && r.getStaleness() <= MAX_FRAME_AGE_MS && r.getFiducialResults() != null) {
                    for (LLResultTypes.FiducialResult t : r.getFiducialResults()) {
                        int id = t.getFiducialId();
                        ids += id + " ";
                        double tx = t.getTargetXDegrees();
                        if (id >= group && id < group+4 && Double.isFinite(tx)) {
                            int bit = 1 << (id-group);
                            if ((matchedMask & bit) == 0) {
                                matchedMask |= bit;
                                min = Math.min(min, tx);
                                max = Math.max(max, tx);
                                n++;
                            }
                        }
                    }
                }

                // Preserve V2's two-tag midpoint and turn direction.
                boolean visible = n >= 2;
                double error = visible ? (min+max)/2 - AIM_OFFSET : Double.NaN;
                boolean aligned = visible && Math.abs(error) <= AIM_TOL;
                if (visible) { seen = true; missingSince = -1; }
                else if (missingSince < 0) missingSince = now;

                if (!aligned) lockSince = -1;
                else if (lockSince < 0) lockSince = now;
                boolean locked = aligned && now-lockSince >= LOCK_SEC;
                double rpm = Math.abs(robot.getLauncherVelocity()) * 60 / TICKS;
                boolean rpmReady = Double.isFinite(rpm) && rpm >= MIN_RPM;
                boolean turnLimited = Math.abs(wrap(robot.getHeading()-startHeading)) >= MAX_TURN;

                double cm = sensor.getDistance(DistanceUnit.CM);
                boolean passage = counter.update(cm, now, feeding, lastFeedAt);
                if (passage) {
                    // Let the ball clear, the flywheel recover and the HIVE tip.
                    nextFeed = now + RECOVERY_SEC;
                    nextIntake = Math.max(nextIntake, now + INTAKE_REST_SEC);
                    if (counter.count >= TARGET_COUNT) finalSince = now;
                }

                String state;
                boolean enable = finalSince < 0 && locked && rpmReady
                        && now >= nextFeed && activeFeed < MAX_ACTIVE_FEED_SEC;
                if (finalSince >= 0) {
                    robot.stopDrive();
                    state = "3 PASSAGES - FINAL CLEAR";
                } else if (!visible) {
                    robot.stopDrive();
                    state = seen && now-missingSince >= 0.20
                            ? "POSSIBLY TIPPED / TAG LOST - WAIT" : "NO CONFIRMED HIVE - WAIT";
                } else if (!aligned) {
                    if (turnLimited) {
                        robot.stopDrive();
                        state = "TURN LIMIT - reposition";
                    } else {
                        double power = Math.copySign(Range.clip(Math.abs(error)*0.025,0.10,0.25),
                                                     error) * TURN_SIGN;
                        // Stop both transport motors before rotating away.
                        if (intakeOn) {
                            robot.setIntake(0);
                            intakeOn = false;
                            nextIntake = Math.max(nextIntake, now + INTAKE_REST_SEC);
                        }
                        if (feeding) { robot.setFeeder(0); feeding = false; }
                        robot.arcadeDrive(0, power);
                        state = "ALIGNING";
                    }
                } else {
                    robot.stopDrive();
                    state = !locked ? "CONFIRMING HIVE LOCK"
                            : !rpmReady ? "WAIT RPM"
                            : now < nextFeed ? "RECOVER / CHECK HIVE"
                            : enable ? "FEEDING" : "FEED TIME LIMIT";
                }

                // Continuous gating: losing the HIVE or RPM disables BOTH motors.
                // Intake pulses advance the remaining two preloads; the feeder
                // stays on during the pulse gaps so balls can separate.
                if (!enable && intakeOn) {
                    robot.setIntake(0);
                    intakeOn = false;
                    nextIntake = Math.max(nextIntake, now + INTAKE_REST_SEC);
                }
                if (feeding != enable) {
                    robot.setFeeder(enable ? RobotHardware.FEEDER_POWER : 0);
                    feeding = enable;
                    if (feeding) feederSince = now;
                }
                if (intakeOn && now-pulseSince >= INTAKE_PULSE_SEC) {
                    robot.setIntake(0);
                    intakeOn = false;
                    nextIntake = Math.max(nextIntake, now + INTAKE_REST_SEC);
                } else if (!intakeOn && feeding && now >= nextIntake
                        && now-feederSince >= FEEDER_LEAD_SEC) {
                    robot.setIntake(RobotHardware.INTAKE_POWER);
                    intakeOn = true;
                    pulseSince = now;
                }

                if (finalSince >= 0 && now-finalSince >= FINAL_CLEAR_SEC) {
                    result = "COMPLETE - three feeder passages detected";
                    break;
                }
                if (finalSince < 0 && activeFeed >= MAX_ACTIVE_FEED_SEC) {
                    result = "FEED TIME LIMIT - launch count unverified";
                    break;
                }

                // Keep the control loop fast; telemetry only at 10 Hz.
                if (now >= nextDisplay) {
                    telemetry.addData("State", state);
                    telemetry.addData("Visible IDs", ids);
                    telemetry.addData("Selected group", "%d-%d", group, group+3);
                    telemetry.addData("Matching tags", n);
                    telemetry.addData("Aim error", "%.2f", error);
                    telemetry.addData("RPM", "%.0f / %.0f", rpm, TARGET_RPM);
                    telemetry.addData("Pollen passages", "%d / %d", counter.count, TARGET_COUNT);
                    telemetry.addData("Sensor cm", "%.2f", cm);
                    telemetry.addData("Feeder", feeding ? "ON" : "OFF");
                    telemetry.addData("Intake", intakeOn ? "PULSE ON" : "OFF");
                    telemetry.addData("Active feed sec", "%.2f / %.1f", activeFeed, MAX_ACTIVE_FEED_SEC);
                    telemetry.update();
                    nextDisplay = now + 0.10;
                }
                sleep(10);
            }

            robot.stopAll();
            telemetry.addData("Result", isStopRequested() ? "STOPPED" : result);
            telemetry.addData("Pollen passages", "%d / %d", counter.count, TARGET_COUNT);
            telemetry.addLine("Passage count is not verified HIVE scoring.");
            telemetry.update();
        } finally {
            try { robot.stopAll(); }
            finally { if (ll != null) ll.stop(); }
        }
    }
}
