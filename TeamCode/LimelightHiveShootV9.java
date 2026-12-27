package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import java.util.Arrays;
import java.util.List;

/**
 * Combined RED / BLUE HIVE aiming and three-preload autonomous.
 * Requires the existing RobotHardware class, Limelight AprilTag pipeline 0,
 * and exactly three physically preloaded pollen. Start with the intake toward
 * the audience perimeter wall and the rear launcher toward your alliance HIVE.
 * Choose Limelight RED Hive Shoot V9 or Limelight BLUE Hive Shoot V9
 * directly in the Driver Station Autonomous menu before INIT.
 * Before INIT, physically place Wall-E upright. This OpMode never commands
 * its servo. Shared RobotHardware.init() must also leave Wall-E untouched.
 * Leave the next six inches and turning space clear.
 * Back away from the wall, stop, aim, then launch all three.
 * V9: two independently registered Autonomous classes in one file.
 * Same V7 movement and shooting, same V8 disabled pusher control.
 * No garden collection, parking, or extra translation.
 */
public final class LimelightHiveShootV9 {
    private LimelightHiveShootV9() {}

    // Explicitly register two distinct classes as AUTONOMOUS entries.
    // No annotation on the nested classes: avoid duplicate registration.
    @OpModeRegistrar
    public static void registerHiveAutos(OpModeManager manager) {
        manager.register(new OpModeMeta.Builder()
                .setName("Limelight RED Hive Shoot V9")
                .setGroup("BIOBUZZ")
                .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                .build(), LimelightRedHiveShootV9.class);
        manager.register(new OpModeMeta.Builder()
                .setName("Limelight BLUE Hive Shoot V9")
                .setGroup("BIOBUZZ")
                .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                .build(), LimelightBlueHiveShootV9.class);
    }

    // Both sides of the selected alliance; never combine opposite-alliance tags.
    private enum Alliance {
        RED(30, 34), BLUE(38, 42);
        final int[] groups;
        Alliance(int first, int second) { groups = new int[]{first, second}; }
        String range() { return groups[0] + "-" + (groups[1]+3); }
    }

    public static final class LimelightRedHiveShootV9 extends HiveShootBase {
        public LimelightRedHiveShootV9() { super(Alliance.RED); }
    }

    public static final class LimelightBlueHiveShootV9 extends HiveShootBase {
        public LimelightBlueHiveShootV9() { super(Alliance.BLUE); }
    }

    // Shared implementation, not registered as a menu entry itself.
    public static abstract class HiveShootBase extends LinearOpMode {

        private final RobotHardware robot = new RobotHardware();
        private Limelight3A limelight;
        private RevColorSensorV3 sensor;

        private static final int PIPELINE = 0;
        private final Alliance alliance; // Fixed by the selected Autonomous class.

        private HiveShootBase(Alliance alliance) {
            this.alliance = alliance;
        }
        private static final double[] TAG_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

        // Same mounting constants and turn sign as the earlier LL autonomous.
        private static final double CAMERA_HEIGHT_IN = 9.5;
        private static final double TAG_HEIGHT_IN = 50.0;
        private static final double PITCH_UP_DEG = 31.0;
        private static final double AIM_OFFSET_DEG = 0.0;
        private static final double AIM_TOL_DEG = 1.0;
        private static final double FEED_AIM_TOL_DEG = 2.0;
        private static final double TURN_SIGN = 1.0;
        private static final double TURN_KP = 0.025;
        private static final double MIN_TURN_POWER = 0.12;
        private static final double MAX_TURN_POWER = 0.25;
        // The 6-inch wall retreat is unchanged. Search only by turning in place.
        // Search headings are relative to the verified retreat heading.
        private static final double MAX_TURN_DEG = 60.0;
        private static final double[] SEARCH_OFFSETS_DEG = {20.0, 50.0, -20.0, -50.0, 0.0};
        // Existing AutoWC drivetrain convention: positive steer decreases IMU yaw.
        private static final double IMU_TURN_SIGN = -1.0;
        private static final double SEARCH_POWER = 0.23;
        private static final double SEARCH_TOL_DEG = 2.0;
        private static final double SEARCH_DWELL_SEC = 0.20;
        private static final double SEARCH_START_DELAY_SEC = 0.15;
        private static final double FINE_ZONE_DEG = 5.0;
        private static final double FINE_BASE_POWER = 0.14;
        private static final double FINE_MAX_POWER = 0.21;
        private static final double FINE_PULSE_SEC = 0.085;
        private static final double FINE_SETTLE_SEC = 0.13;
        private static final double COARSE_STALL_SEC = 0.35;
        private static final double MAX_FRAME_AGE_MS = 150.0;
        private static final double LOCK_SEC = 0.25;
        private static final int LOCK_FRAMES = 3;

        // Trial trim: 50 RPM lower than working V2 for the six-inch closer shot.
        // Actual launch speed still needs on-field verification. INIT trim is unchanged.
        private static final double DEFAULT_RPM = 2500.0;
        private static final double MIN_SETPOINT = 2450.0, MAX_SETPOINT = 2800.0;
        private static final double RPM_STEP = 50.0;
        private static final double TICKS_PER_REV = 28.0;
        private static final double RPM_LOW_TOL = 100.0, RPM_HIGH_TOL = 50.0;
        private static final double RPM_STABLE_SEC = 0.15;

        // Initial perimeter clearance: +1 = intake forward, -1 = rear launcher.
        // Reuse the drivetrain calibration and direction from the earlier V6 test.
        private static final double RETREAT_IN = 6.0;
        private static final double RETREAT_SIGN = -1.0;
        private static final double RETREAT_TOL_IN = 0.45;
        private static final double RETREAT_MIN_IN = 5.25;
        private static final double RETREAT_MAX_IN = 7.5;
        private static final double RETREAT_TIMEOUT_SEC = 3.0;
        private static final double RETREAT_MIN_POWER = 0.25;
        private static final double RETREAT_MAX_POWER = 0.50;
        private static final double RETREAT_MAX_IMBALANCE_IN = 2.0;
        private static final double RETREAT_MAX_HEADING_ERROR_DEG = 10.0;
        private static final long RETREAT_SETTLE_MS = 120;

        private static final double AIM_TIMEOUT_SEC = 12.5;
        private static final int TARGET_COUNT = 3;
        private static final double FEED_TIMEOUT_SEC = 12.0;
        private static final double RECOVERY_SEC = 0.75;
        private static final double FEEDER_LEAD_SEC = 0.20;
        private static final double INTAKE_PULSE_SEC = 0.40;
        private static final double INTAKE_REST_SEC = 0.50;
        private static final double SENSOR_THRESHOLD_CM = 6.0;
        private static final double HYSTERESIS_CM = 0.30;
        private static final double DEBOUNCE_SEC = 0.025;
        private static final double PASSAGE_COAST_SEC = 0.35;
        private static final double CLEAR_FEED_SEC = 0.35;
        private static final double FINAL_FLYWHEEL_SEC = 0.30;
        private static final double MAX_RUN_SEC = 29.0;

        // Always accept either selected-alliance group until the final aiming lock.
        private int lockedGroup = 0;
        private double targetRpm = DEFAULT_RPM;
        private String visibleIds = "NONE", detectionStatus = "WAITING";
        private String finalStatus = "STOPPED";
        private int passageCount = 0;
        private double retreatInches = 0.0;
        private String retreatStatus = "NOT STARTED";

        private static final class Aim {
            final int group, count;
            final double tx, ty, timestamp;
            final String method;
            Aim(int group, int count, double tx, double ty, double timestamp, String method) {
                this.group = group; this.count = count; this.tx = tx; this.ty = ty;
                this.timestamp = timestamp; this.method = method;
            }
        }

        private static double wrap(double angle) {
            return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(angle)),
                                             Math.cos(Math.toRadians(angle))));
        }

        private double rpm() {
            return Math.abs(robot.getLauncherVelocity()) * 60.0 / TICKS_PER_REV;
        }

        private boolean rpmInBand(double value) {
            return Double.isFinite(value) && value >= targetRpm - RPM_LOW_TOL
                    && value <= targetRpm + RPM_HIGH_TOL;
        }

        private void stopTransport() {
            robot.setIntake(0);
            robot.setFeeder(0);
        }

        // No pusher mapping, position commands, or toggles in this OpMode.
        // Stop only the drive, intake, feeder and launcher. Avoid stopAll(),
        // whose implementation in RobotHardware may also move the pusher.
        private void stopMotionOnly() {
            robot.stopDrive();
            stopTransport();
            robot.setLauncherVelocity(0);
        }

        // Move straight off the wall toward the HIVE before spinning up or aiming.
        // Encoders must verify forward progress in the requested direction on
        // BOTH sides. Unlike a timed pulse, a stalled retreat cannot enable a shot.
        private boolean retreatFromPerimeter(ElapsedTime clock) {
            robot.stopDrive();
            stopTransport();
            robot.setLauncherVelocity(0);

            final double scale = RobotHardware.TICKS_PER_INCH * RobotHardware.DRIVE_CALIBRATION;
            final double startHeading = robot.getHeading();
            final int leftStart = robot.getLeftTicks(), rightStart = robot.getRightTicks();
            if (!Double.isFinite(scale) || scale <= 0 || !Double.isFinite(startHeading)) {
                retreatStatus = "INVALID ENCODER CALIBRATION OR IMU";
                return false;
            }

            ElapsedTime moveClock = new ElapsedTime();
            double nextReport = 0;
            try {
                while (opModeIsActive() && moveClock.seconds() < RETREAT_TIMEOUT_SEC
                        && clock.seconds() < MAX_RUN_SEC) {
                    double left = RETREAT_SIGN*(robot.getLeftTicks()-leftStart)/scale;
                    double right = RETREAT_SIGN*(robot.getRightTicks()-rightStart)/scale;
                    retreatInches = (left+right)/2.0;
                    double heading = robot.getHeading();
                    if (!Double.isFinite(heading)
                            || Math.abs(wrap(heading-startHeading)) > RETREAT_MAX_HEADING_ERROR_DEG) {
                        retreatStatus = "HEADING ERROR DURING RETREAT";
                        return false;
                    }
                    if (Math.min(left,right) < -0.75
                            || Math.abs(left-right) > RETREAT_MAX_IMBALANCE_IN
                            || Math.max(left,right) > RETREAT_MAX_IN) {
                        retreatStatus = "WRONG DIRECTION / DRIVE IMBALANCE / EXCESS TRAVEL";
                        return false;
                    }
                    if (retreatInches >= RETREAT_IN-RETREAT_TOL_IN
                            && Math.min(left,right) >= RETREAT_MIN_IN) break;

                    // Slow near the target while retaining enough power to move.
                    double remaining = Math.max(RETREAT_IN-retreatInches,
                            RETREAT_MIN_IN-Math.min(left,right));
                    double power = Range.clip(remaining*0.13, RETREAT_MIN_POWER, RETREAT_MAX_POWER);
                    // Same correction sign as LimelightHiveShootTestV6.
                    double steer = Range.clip(wrap(heading-startHeading)*0.025, -0.15, 0.15);
                    robot.arcadeDrive(RETREAT_SIGN*power, steer);
                    if (moveClock.seconds() >= nextReport) {
                        telemetry.addData("State", "MOVING AWAY FROM PERIMETER");
                        telemetry.addData("Retreat inches", "%.2f / %.2f", retreatInches, RETREAT_IN);
                        telemetry.addData("Left / right inches", "%.2f / %.2f", left, right);
                        telemetry.update();
                        nextReport = moveClock.seconds()+0.10;
                    }
                    sleep(10);
                }
            } finally {
                robot.stopDrive();
            }

            if (!opModeIsActive()) {
                retreatStatus = "STOPPED";
                return false;
            }
            sleep(RETREAT_SETTLE_MS);
            if (!opModeIsActive()) {
                retreatStatus = "STOPPED";
                return false;
            }

            // Recheck ACTUAL encoder travel after stopping, not the requested
            // motor power or time. Also reject a significant turn during retreat.
            double left = RETREAT_SIGN*(robot.getLeftTicks()-leftStart)/scale;
            double right = RETREAT_SIGN*(robot.getRightTicks()-rightStart)/scale;
            double heading = robot.getHeading();
            retreatInches = (left+right)/2.0;
            boolean cleared = Math.min(left,right) >= RETREAT_MIN_IN
                    && Math.max(left,right) <= RETREAT_MAX_IN
                    && Math.abs(left-right) <= RETREAT_MAX_IMBALANCE_IN
                    && Double.isFinite(heading)
                    && Math.abs(wrap(heading-startHeading)) <= RETREAT_MAX_HEADING_ERROR_DEG;
            retreatStatus = cleared ? "RETREAT VERIFIED BY ENCODERS"
                    : "RETREAT INCOMPLETE - NO LAUNCH";
            telemetry.addData("Retreat result", retreatStatus);
            telemetry.addData("Retreat inches", "%.2f / %.2f", retreatInches, RETREAT_IN);
            telemetry.addData("Left / right inches", "%.2f / %.2f", left, right);
            telemetry.update();
            return cleared;
        }

        // A single-marker estimate uses the known marker offset and approximate
        // camera depth. With multiple markers, use their known offsets rather
        // than simply averaging arbitrary tag angles.
        private Aim clusterAim(int group, double[] tx, double[] ty, double timestamp) {
            int n = 0;
            for (double angle : tx) if (Double.isFinite(angle)) n++;
            if (n == 0) return null;

            int a = -1, b = -1;
            double best = -1;
            for (int i = 0; i < 4; i++) {
                for (int j = i + 1; j < 4; j++) {
                    if (!Double.isFinite(tx[i]) || !Double.isFinite(tx[j])
                            || Math.abs(tx[j]-tx[i]) < 0.10
                            || Math.abs(ty[i] - ty[j]) > 12) continue;
                    double span = TAG_OFFSETS_IN[j] - TAG_OFFSETS_IN[i];
                    double score = span + (i <= 1 && j >= 2 ? 20.0 : 0.0);
                    if (score > best) { best = score; a = i; b = j; }
                }
            }

            if (a >= 0) {
                double f = -TAG_OFFSETS_IN[a] / (TAG_OFFSETS_IN[b] - TAG_OFFSETS_IN[a]);
                double px = Math.tan(Math.toRadians(tx[a])) * (1 - f)
                          + Math.tan(Math.toRadians(tx[b])) * f;
                double py = Math.tan(Math.toRadians(ty[a])) * (1 - f)
                          + Math.tan(Math.toRadians(ty[b])) * f;
                return new Aim(group, n, Math.toDegrees(Math.atan(px)),
                        Math.toDegrees(Math.atan(py)), timestamp, "HIVE CENTER: TAG PAIR");
            }
            // Do not silently fallback to a single tag if multiple tags have
            // incompatible geometry or are on opposite-facing surfaces.
            if (n != 1) return null;
            for (int i : new int[]{1, 2, 0, 3}) {
                if (!Double.isFinite(tx[i])) continue;
                double pitch = Math.toRadians(PITCH_UP_DEG);
                double denominator = Math.sin(pitch)
                        + Math.cos(pitch) * Math.tan(Math.toRadians(ty[i]));
                double z = (TAG_HEIGHT_IN - CAMERA_HEIGHT_IN) / denominator;
                if (!Double.isFinite(z) || z < 15.0 || z > 180.0) return null;
                double px = Math.tan(Math.toRadians(tx[i])) - TAG_OFFSETS_IN[i] / z;
                return new Aim(group, 1, Math.toDegrees(Math.atan(px)), ty[i],
                        timestamp, "HIVE CENTER: SINGLE TAG ESTIMATE");
            }
            return null;
        }

        private int stripForId(int id) {
            for (int strip = 0; strip < alliance.groups.length; strip++) {
                int first = alliance.groups[strip];
                if (id >= first && id <= first + 3) return strip;
            }
            return -1;
        }

        private Aim readAim(int requiredGroup) {
            visibleIds = "NONE";
            detectionStatus = "NO CAMERA FRAME";
            LLResult result = limelight.getLatestResult();
            if (result == null) return null;
            double age = result.getStaleness(), timestamp = result.getTimestamp();
            if (!Double.isFinite(age) || age < 0 || age > MAX_FRAME_AGE_MS
                    || !Double.isFinite(timestamp)) {
                detectionStatus = "STALE CAMERA FRAME";
                return null;
            }

            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (!result.isValid() || tags == null || tags.isEmpty()) {
                detectionStatus = "NO APRILTAG";
                return null;
            }

            double[][] tx = new double[2][4], ty = new double[2][4];
            for (int i = 0; i < 2; i++) {
                Arrays.fill(tx[i], Double.NaN);
                Arrays.fill(ty[i], Double.NaN);
            }
            StringBuilder ids = new StringBuilder();
            for (LLResultTypes.FiducialResult tag : tags) {
                if (tag == null) continue;
                int id = tag.getFiducialId();
                ids.append(id).append(' ');
                int strip = stripForId(id);
                if (strip < 0) continue; // Reject opposite-alliance and unrelated tags.
                double x = tag.getTargetXDegrees(), y = tag.getTargetYDegrees();
                if (!Double.isFinite(x) || !Double.isFinite(y)
                        || Math.abs(x) >= 55 || Math.abs(y) >= 55) continue;
                int index = id - alliance.groups[strip];
                tx[strip][index] = x;
                ty[strip][index] = y;
            }
            visibleIds = ids.length() == 0 ? "NONE" : ids.toString();

            Aim[] candidates = new Aim[2];
            for (int i = 0; i < 2; i++)
                candidates[i] = clusterAim(alliance.groups[i], tx[i], ty[i], timestamp);

            Aim answer;
            if (requiredGroup != 0) {
                // Keep the selected alliance strip fixed through pre-feed validation.
                if (requiredGroup == alliance.groups[0]) answer = candidates[0];
                else if (requiredGroup == alliance.groups[1]) answer = candidates[1];
                else answer = null;
            } else if (candidates[0] == null) {
                answer = candidates[1];
            } else if (candidates[1] == null) {
                answer = candidates[0];
            } else {
                // Same V7 behavior: aim at the higher strip if both are visible.
                answer = candidates[0].ty >= candidates[1].ty ? candidates[0] : candidates[1];
            }
            detectionStatus = answer == null ? "NO USABLE " + alliance + " TAG GROUP (" + alliance.range() + ")"
                    : alliance + " " + answer.group + "-" + (answer.group+3) + " ACCEPTED | " + answer.method;
            return answer;
        }

        private void report(String state, Aim aim, double currentRpm, double cm) {
            telemetry.addData("State", state);
            telemetry.addData("Retreat inches", "%.2f / %.2f", retreatInches, RETREAT_IN);
            telemetry.addData("Retreat result", retreatStatus);
            telemetry.addData("Limelight", detectionStatus);
            telemetry.addData("Visible AprilTag IDs", visibleIds);
            int group = lockedGroup != 0 ? lockedGroup : aim != null ? aim.group : 0;
            telemetry.addData("Alliance", alliance.name());
            telemetry.addData("Hive strip", group == 0 ? "AUTO (" + alliance.range() + ")"
                    : group + "-" + (group + 3));
            if (aim != null) {
                telemetry.addData("Match count", aim.count);
                telemetry.addData("Aim error (deg)", "%.2f", aim.tx - AIM_OFFSET_DEG);
                telemetry.addData("TY (deg)", "%.2f", aim.ty);
            }
            telemetry.addData("RPM", "%.0f / %.0f", currentRpm, targetRpm);
            telemetry.addData("Pollen sensor cm", "%.2f", cm);
            telemetry.addData("Pollen passages", "%d / %d%s", passageCount, TARGET_COUNT,
                    sensor == null ? " (sensor not mapped)" : "");
            telemetry.addData("Wall-E", "CONTROL DISABLED - verify upright");
            telemetry.update();
        }

        private static final class AimLock {
            double since = -1, lastFrameTime = -1, lastStamp = Double.NaN, anchorHeading;
            int frames = 0, group = 0;
            void reset() {
                since = lastFrameTime = -1; lastStamp = Double.NaN; frames = 0; group = 0;
            }
            boolean update(Aim aim, double now, double heading) {
                if (aim == null || !Double.isFinite(heading)
                        || Math.abs(aim.tx - AIM_OFFSET_DEG) > AIM_TOL_DEG) {
                    reset(); return false;
                }
                if (frames > 0 && (aim.group != group || Math.abs(wrap(heading - anchorHeading)) > 0.7
                        || aim.timestamp < lastStamp || now - lastFrameTime > 0.15)) reset();
                if (frames == 0) { anchorHeading = heading; since = now; group = aim.group; }
                if (frames == 0 || aim.timestamp > lastStamp) {
                    frames++; lastStamp = aim.timestamp; lastFrameTime = now;
                }
                return frames >= LOCK_FRAMES && now - since >= LOCK_SEC;
            }
        }

        // Alignment motion only. Never commands translation, feeder or intake.
        // The caller continues to require a fresh stable aim plus ready RPM.
        private final class AlignmentMotion {
            private double lastStamp = Double.NaN, lastNewFrameAt = -1;
            private double lostSince = -1, dwellSince = -1;
            private double searchSign = 1.0, preferredSign = 1.0;
            private int searchLeg = 0;
            private double pulseUntil = -1, pulseHeading, pulsePower, pulseTravel;
            private double settleUntil = -1, finePower = FINE_BASE_POWER;
            private boolean pulsing = false;
            private double coarseSince = -1, coarseHeading;
            private double coarseSign = 0, coarseFloor = MIN_TURN_POWER;

            // Reject repeated results if their timestamp has stopped advancing.
            // The existing readAim() still checks camera validity and staleness.
            Aim fresh(Aim aim, double now) {
                if (aim == null) return null;
                if (!Double.isFinite(lastStamp) || aim.timestamp > lastStamp) {
                    lastStamp = aim.timestamp;
                    lastNewFrameAt = now;
                }
                if (aim.timestamp < lastStamp || now-lastNewFrameAt > 0.15) return null;
                return aim;
            }

            private void resetFine() {
                pulsing = false;
                pulseUntil = settleUntil = -1;
                finePower = FINE_BASE_POWER;
            }

            private void resetCoarse() {
                coarseSince = -1;
                coarseSign = 0;
                coarseFloor = MIN_TURN_POWER;
            }

            // Search in the last useful direction first, while limiting the
            // sweep to the verified post-retreat heading. Pause at waypoints
            // so the camera can see a tag even with motion blur during turns.
            String search(double now, double offset) {
                resetFine();
                resetCoarse();
                if (lostSince < 0) {
                    lostSince = now;
                    searchSign = preferredSign;
                    searchLeg = offset*searchSign > SEARCH_OFFSETS_DEG[0] ? 1 : 0;
                    dwellSince = -1;
                }
                if (now-lostSince < SEARCH_START_DELAY_SEC) {
                    robot.stopDrive();
                    return "WAITING FOR FRESH HIVE TAG";
                }

                double target = searchSign*SEARCH_OFFSETS_DEG[searchLeg];
                double remaining = target-offset;
                if (Math.abs(remaining) <= SEARCH_TOL_DEG) {
                    robot.stopDrive();
                    if (dwellSince < 0) dwellSince = now;
                    if (now-dwellSince >= SEARCH_DWELL_SEC) {
                        searchLeg = (searchLeg+1)%SEARCH_OFFSETS_DEG.length;
                        dwellSince = -1;
                    }
                    return "SEARCH PAUSE - CHECKING HIVE TAGS";
                }

                dwellSince = -1;
                double power = Math.copySign(Range.clip(Math.abs(remaining)*0.025,
                        0.16, SEARCH_POWER), remaining)*IMU_TURN_SIGN;
                robot.arcadeDrive(0, power);
                return "SEARCHING FOR HIVE - IN-PLACE TURN";
            }

            void targetSeen(double error) {
                // A visible target immediately interrupts the sweep.
                lostSince = dwellSince = -1;
                if (Math.abs(error) > AIM_TOL_DEG)
                    preferredSign = Math.signum(error*TURN_SIGN*IMU_TURN_SIGN);
            }

            // Returns true only when the drive is stopped and past the
            // post-pulse settling interval. The existing AimLock still checks
            // the 1-degree tolerance, frame count and stationary IMU.
            boolean stationaryReady(double now, double heading) {
                resetCoarse();
                if (pulsing) {
                    finishPulse(now, heading);
                    return false;
                }
                robot.stopDrive();
                return now >= settleUntil;
            }

            private void finishPulse(double now, double heading) {
                robot.stopDrive();
                double moved = Math.abs(wrap(heading-pulseHeading));
                // Escalate gently if the wheels did not break static friction.
                finePower = moved < 0.25
                        ? Math.min(FINE_MAX_POWER, finePower+0.025)
                        : FINE_BASE_POWER;
                pulsing = false;
                settleUntil = now+FINE_SETTLE_SEC;
            }

            String correct(double error, double now, double heading) {
                if (pulsing) {
                    double travel = Math.abs(wrap(heading-pulseHeading));
                    boolean reversed = Math.signum(error*TURN_SIGN) != Math.signum(pulsePower);
                    if (now >= pulseUntil || travel >= pulseTravel || reversed) {
                        finishPulse(now, heading);
                        return "SETTLING AFTER FINE AIM";
                    }
                    robot.arcadeDrive(0, pulsePower);
                    return "FINE AIM PULSE";
                }
                if (now < settleUntil) {
                    robot.stopDrive();
                    return "SETTLING AFTER FINE AIM";
                }
                if (Math.abs(error) <= FINE_ZONE_DEG) {
                    resetCoarse();
                    // Only a short turn; stop early if IMU shows enough motion.
                    pulseHeading = heading;
                    pulseTravel = Math.max(0.55, Math.abs(error)*0.70);
                    pulseUntil = now+FINE_PULSE_SEC;
                    pulsePower = Math.copySign(finePower, error)*TURN_SIGN;
                    pulsing = true;
                    robot.arcadeDrive(0, pulsePower);
                    return "FINE AIM PULSE";
                }

                resetFine();
                double sign = Math.signum(error);
                if (coarseSince < 0 || coarseSign != sign) {
                    coarseSince = now;
                    coarseHeading = heading;
                    coarseSign = sign;
                    coarseFloor = MIN_TURN_POWER;
                } else if (Math.abs(wrap(heading-coarseHeading)) >= 0.8) {
                    coarseSince = now;
                    coarseHeading = heading;
                    coarseFloor = MIN_TURN_POWER;
                } else if (now-coarseSince >= COARSE_STALL_SEC) {
                    coarseFloor = Math.min(0.22, coarseFloor+0.03);
                    coarseSince = now;
                    coarseHeading = heading;
                }
                // Identical V6 proportional direction and maximum power.
                double power = Math.copySign(Range.clip(Math.abs(error)*TURN_KP,
                        coarseFloor, MAX_TURN_POWER), error)*TURN_SIGN;
                robot.arcadeDrive(0, power);
                return "COARSE HIVE ALIGNMENT";
            }
        }

        // Use an actual near -> clear transition, with debounce and a recent
        // feed command. This detects a passage at the sensor, not a scored goal.
        private static final class PassageCounter {
            boolean occupied = false, qualified = false;
            double nearSince = -1, clearSince = -1;
            boolean update(double cm, double now, boolean feeding, double lastFeedAt) {
                boolean near = Double.isFinite(cm) && cm > 0 && cm <= SENSOR_THRESHOLD_CM;
                boolean clear = cm == Double.POSITIVE_INFINITY
                        || (Double.isFinite(cm) && cm >= SENSOR_THRESHOLD_CM + HYSTERESIS_CM);
                nearSince = near ? (nearSince < 0 ? now : nearSince) : -1;
                clearSince = clear ? (clearSince < 0 ? now : clearSince) : -1;
                boolean recentFeed = feeding || (lastFeedAt >= 0 && now-lastFeedAt <= PASSAGE_COAST_SEC);
                if (!recentFeed) qualified = false;
                if (nearSince >= 0 && now-nearSince >= DEBOUNCE_SEC) {
                    if (!occupied) { occupied = true; qualified = false; }
                    if (feeding) qualified = true;
                }
                if (occupied && clearSince >= 0 && now-clearSince >= DEBOUNCE_SEC) {
                    boolean passage = qualified && recentFeed;
                    occupied = false; qualified = false;
                    return passage;
                }
                return false;
            }
        }

        // Align once to a valid, fresh selected-alliance target before the volley.
        // Once transport begins, preserve that heading for all three preloads:
        // a tipped HIVE may obscure or move its AprilTags after the first shot.
        // Abort if the robot itself moves off its verified firing heading.
        private void shootThree(ElapsedTime clock, double firingHeading, PassageCounter counter) {
            double start = clock.seconds(), lastFeedAt = -1, feederSince = -1;
            double pulseSince = -1, nextPulse = start, rpmSince = start-RPM_STABLE_SEC;
            double nextFeed = start, nextReport = 0, finalPassageAt = -1;
            double clearUntil = -1;
            boolean feeding = false, intakeOn = false, volleyStarted = false;
            double lastStamp = Double.NaN, lastNewStampTime = start;
            while (opModeIsActive() && clock.seconds() < MAX_RUN_SEC
                    && clock.seconds()-start < FEED_TIMEOUT_SEC+CLEAR_FEED_SEC+FINAL_FLYWHEEL_SEC) {
                double now = clock.seconds();
                robot.stopDrive();
                double heading = robot.getHeading();
                if (!Double.isFinite(heading) || Math.abs(wrap(heading-firingHeading)) > 1.5) {
                    finalStatus = "FIRING HEADING LOST - STOPPED";
                    return;
                }
                if (feeding) lastFeedAt = now;
                double speed = rpm();
                double cm = sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.CM);

                // Count each debounced near-to-clear passage only once.
                if (sensor != null && passageCount < TARGET_COUNT
                        && counter.update(cm, now, feeding, lastFeedAt)) {
                    passageCount++;
                    // Stop the intake immediately. Keep the existing feeder
                    // clearance interval so this pollen can finish entering
                    // the launcher before waiting for the next one.
                    robot.setIntake(0);
                    intakeOn = false;
                    rpmSince = -1;
                    clearUntil = now+CLEAR_FEED_SEC;
                    nextFeed = now+RECOVERY_SEC;
                    nextPulse = Math.max(nextPulse, now+INTAKE_REST_SEC);
                    if (passageCount == TARGET_COUNT) finalPassageAt = now;
                }

                if (finalPassageAt >= 0) {
                    robot.setIntake(0);
                    boolean clearFeed = now-finalPassageAt < CLEAR_FEED_SEC
                            && rpmInBand(speed);
                    robot.setFeeder(clearFeed ? RobotHardware.FEEDER_POWER : 0);
                    feeding = clearFeed;
                    if (now-finalPassageAt >= CLEAR_FEED_SEC+FINAL_FLYWHEEL_SEC) {
                        finalStatus = "COMPLETE - THREE SENSOR PASSAGES; VERIFY HIVE";
                        return;
                    }
                    if (now >= nextReport) {
                        report("CLEARING THIRD POLLEN", null, speed, cm);
                        nextReport = now+0.10;
                    }
                    sleep(10);
                    continue;
                }

                // If the sensor is missing/unreliable, make a bounded attempt
                // to feed the three physical preloads, but never claim 3 counted.
                if (now-start >= FEED_TIMEOUT_SEC) {
                    finalStatus = "FEED TIME LIMIT - " + passageCount + "/" + TARGET_COUNT
                            + " PASSAGES CONFIRMED; VERIFY HIVE";
                    return;
                }

                Aim aim = null;
                if (!volleyStarted) {
                    // A valid live tag is still mandatory before ANY launch.
                    aim = readAim(lockedGroup);
                    if (aim != null && (!Double.isFinite(lastStamp) || aim.timestamp > lastStamp)) {
                        lastStamp = aim.timestamp; lastNewStampTime = now;
                    }
                    if (aim == null || now-lastNewStampTime > 0.15
                            || aim.timestamp < lastStamp
                            || Math.abs(aim.tx-AIM_OFFSET_DEG) > FEED_AIM_TOL_DEG) {
                        finalStatus = "AIM LOST BEFORE FIRST FEED - STOPPED";
                        return;
                    }
                } else {
                    // Keep the validated IMU heading rather than chasing a
                    // moving tag or aborting just because the HIVE has tipped.
                    detectionStatus = "INITIAL " + alliance + " HIVE HEADING LOCKED";
                }

                if (!rpmInBand(speed)) rpmSince = -1;
                else if (rpmSince < 0) rpmSince = now;

                if (now < clearUntil) {
                    robot.setIntake(0);
                    intakeOn = false;
                    feeding = rpmInBand(speed);
                    robot.setFeeder(feeding ? RobotHardware.FEEDER_POWER : 0);
                    if (now >= nextReport) {
                        report("CLEARING POLLEN " + passageCount, aim, speed, cm);
                        nextReport = now+0.10;
                    }
                    sleep(10);
                    continue;
                }

                boolean enable = rpmInBand(speed) && now-rpmSince >= RPM_STABLE_SEC
                        && now >= nextFeed;
                if (enable != feeding) {
                    robot.setFeeder(enable ? RobotHardware.FEEDER_POWER : 0);
                    feeding = enable;
                    if (enable) {
                        feederSince = now;
                        volleyStarted = true;
                    }
                }

                // Keep V1's intake pulse and feeder lead timings.
                if (intakeOn && (!feeding || now-pulseSince >= INTAKE_PULSE_SEC)) {
                    robot.setIntake(0); intakeOn = false;
                    nextPulse = now+INTAKE_REST_SEC;
                } else if (!intakeOn && feeding && now >= nextPulse
                        && now-feederSince >= FEEDER_LEAD_SEC) {
                    robot.setIntake(RobotHardware.INTAKE_POWER);
                    intakeOn = true; pulseSince = now;
                }
                if (now >= nextReport) {
                    String state = now < nextFeed ? "RECOVERING BETWEEN POLLEN"
                            : feeding ? "SHOOTING THREE PRELOADS" : "WAITING FOR RPM RECOVERY";
                    report(state, aim, speed, cm);
                    nextReport = now+0.10;
                }
                sleep(10);
            }
            finalStatus = isStopRequested() ? "STOPPED"
                    : "TIME LIMIT - " + passageCount + "/" + TARGET_COUNT + " PASSAGES; VERIFY HIVE";
        }

        @Override public void runOpMode() {
            boolean initialized = false;
            try {
                robot.init(hardwareMap);
                initialized = true;
                stopMotionOnly();
                sensor = hardwareMap.tryGet(RevColorSensorV3.class, "pollenSensor");
                limelight = hardwareMap.get(Limelight3A.class, "limelight");
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(PIPELINE);
                limelight.start();

                boolean lastUp = false, lastDown = false;
                while (!isStarted() && !isStopRequested()) {
                    boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                    if (up && !lastUp) targetRpm = Math.min(MAX_SETPOINT, targetRpm+RPM_STEP);
                    if (down && !lastDown) targetRpm = Math.max(MIN_SETPOINT, targetRpm-RPM_STEP);
                    lastUp = up; lastDown = down;
                    Aim aim = readAim(0);
                    telemetry.addLine("Selected Autonomous: " + alliance + " HIVE");
                    telemetry.addLine("Load THREE pollen. Intake toward wall; launcher toward selected HIVE.");
                    telemetry.addLine("Keep Wall-E physically upright; servo control disabled here.");
                    telemetry.addLine("Keep the 6-inch retreat path and turning area clear.");
                    telemetry.addLine("UP/DOWN: RPM +/-50");
                    telemetry.addLine("START: retreat 6 inches, search if needed, align and shoot three.");
                    report(aim != null ? "READY - " + alliance + " HIVE VISIBLE" : "WAITING FOR " + alliance + " HIVE",
                            aim, rpm(), sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.CM));
                    sleep(40);
                }
                if (isStopRequested()) return;

                ElapsedTime clock = new ElapsedTime();
                if (!retreatFromPerimeter(clock)) {
                    finalStatus = isStopRequested() ? "STOPPED" : retreatStatus + " - NO SHOT";
                    return;
                }
                // Start the original V2 aiming window AFTER the retreat.
                final double aimStart = clock.seconds();
                double startHeading = robot.getHeading();
                if (!Double.isFinite(startHeading)) {
                    finalStatus = "INVALID IMU - NO SHOT";
                    return;
                }
                lockedGroup = 0;
                AimLock lock = new AimLock();
                AlignmentMotion motion = new AlignmentMotion();
                PassageCounter counter = new PassageCounter();
                double rpmSince = -1, nextReport = 0;
                // Spin up only after verified retreat and with a recognized selected-alliance target.
                boolean spinning = false;
                while (opModeIsActive() && clock.seconds()-aimStart < AIM_TIMEOUT_SEC
                        && clock.seconds() < MAX_RUN_SEC) {
                    double now = clock.seconds();
                    stopTransport();
                    Aim aim = motion.fresh(readAim(0), now);
                    double speed = rpm();
                    double heading = robot.getHeading();
                    double cm = sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.CM);
                    if (sensor != null) counter.update(cm, now, false, -1);
                    if (!Double.isFinite(heading)) {
                        finalStatus = "INVALID IMU - NO SHOT"; return;
                    }
                    double offset = wrap(heading-startHeading);
                    if (Math.abs(offset) > MAX_TURN_DEG) {
                        finalStatus = "TURN LIMIT - REPOSITION ROBOT"; return;
                    }
                    String state;
                    if (aim == null) {
                        lock.reset();
                        rpmSince = -1;
                        if (spinning) { robot.setLauncherVelocity(0); spinning = false; }
                        state = motion.search(now, offset);
                    } else {
                        double error = aim.tx-AIM_OFFSET_DEG;
                        motion.targetSeen(error);
                        if (!spinning) {
                            robot.setLauncherVelocity(targetRpm*TICKS_PER_REV/60.0);
                            spinning = true;
                        }
                        if (!rpmInBand(speed)) rpmSince = -1;
                        else if (rpmSince < 0) rpmSince = now;
                        if (Math.abs(error) > AIM_TOL_DEG) {
                            lock.reset();
                            state = motion.correct(error, now, heading);
                        } else {
                            boolean settled = motion.stationaryReady(now, heading);
                            if (!settled) lock.reset();
                            boolean locked = settled && lock.update(aim, now, heading);
                            boolean rpmReady = rpmInBand(speed) && now-rpmSince >= RPM_STABLE_SEC;
                            state = !locked ? "CONFIRMING AIM" : "ALIGNED - WAITING FOR RPM";
                            if (locked && rpmReady) {
                                lockedGroup = aim.group;
                                report("ALIGNED + RPM READY", aim, speed, cm);
                                shootThree(clock, heading, counter);
                                // V6 stops before any feed on a lost live tag.
                                // Only that exact pre-feed outcome can be retried:
                                // once the volley starts, NEVER start a second one.
                                if ("AIM LOST BEFORE FIRST FEED - STOPPED".equals(finalStatus)
                                        && opModeIsActive()
                                        && clock.seconds()-aimStart < AIM_TIMEOUT_SEC
                                        && clock.seconds() < MAX_RUN_SEC) {
                                    stopTransport();
                                    robot.stopDrive();
                                    lockedGroup = 0;
                                    lock.reset();
                                    motion = new AlignmentMotion();
                                    rpmSince = -1;
                                    finalStatus = "REACQUIRING HIVE BEFORE FIRST FEED";
                                    continue;
                                }
                                return;
                            }
                        }
                    }
                    if (now >= nextReport) {
                        report(state, aim, speed, cm);
                        nextReport = now+0.10;
                    }
                    sleep(10);
                }
                finalStatus = isStopRequested() ? "STOPPED"
                        : "SEARCH / AIM / RPM TIMEOUT - NO SHOT";
            } catch (RuntimeException ex) {
                finalStatus = "ERROR: " + ex.getClass().getSimpleName() + ": " + ex.getMessage();
            } finally {
                try {
                    if (initialized) {
                        // Stop only these four mechanisms. No Wall-E commands.
                        stopMotionOnly();
                    }
                } finally {
                    try { if (limelight != null) limelight.stop(); }
                    finally {
                        telemetry.addData("Final result", finalStatus);
                        telemetry.addData("Retreat inches", "%.2f / %.2f", retreatInches, RETREAT_IN);
                        telemetry.addData("Retreat result", retreatStatus);
                        telemetry.addData("Pollen passages", "%d / %d%s", passageCount, TARGET_COUNT,
                                sensor == null ? " (sensor not mapped)" : "");
                        telemetry.update();
                    }
                }
            }
        }
    }
}
