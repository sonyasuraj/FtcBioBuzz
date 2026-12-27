package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Locale;

/**
 * BIOBUZZ combined TeleOp:
 * - Split Arcade drive: left stick Y = forward/reverse; right stick X = turn
 * - L1 = reverse intake, L2 = continuous intake, R2 = automatic launcher, d-pad up = Wall-E pusher toggle
 * - X (press once) = reset drive encoders and IMU yaw
 * - AprilTag detection runs at the same time as driver control.
 * - Red-goal vision assist reports tag distance/alignment; it does not auto-fire.
 * IMPORTANT: All hardware names must exactly match the Driver Hub Robot Configuration.
 */
@TeleOp(name = "BIOBUZZ Split Arcade V5 + AprilTags", group = "BIOBUZZ")
public class BioBuzzTeleOpV5 extends LinearOpMode {

    // Driver Hub configuration names (copied from RobotHardware.java).
    private static final String LEFT_DRIVE_NAME  = "leftDrive";
    private static final String RIGHT_DRIVE_NAME = "rightDrive";
    private static final String FEEDER_NAME      = "feeder";
    private static final String LAUNCHER_NAME    = "launcher";
    private static final String INTAKE_NAME      = "intake";
    private static final String IMU_NAME         = "imu";
    private static final String PUSHER_NAME      = "Wall-E";
    private static final String WEBCAM_NAME      = "Webcam 1";

    // Mechanism settings copied from RobotHardware.java / RobotTest.java.
    private static final double PUSHER_RETRACTED = 0.0;
    private static final double PUSHER_EXTENDED = 0.5;
    private static final double TARGET_RPM = 2700.0;
    private static final double SPINUP_RPM = 2650.0;
    private static final double MIN_RPM = 2600.0;
    private static final double TICKS_PER_REV = 28.0;
    private static final double LAUNCHER_TARGET_TICKS_PER_SECOND = TARGET_RPM * TICKS_PER_REV / 60.0;
    private static final double INTAKE_PULSE_SEC = 0.30;
    private static final double INTAKE_REST_SEC = 0.60;
    private static final double FEEDER_LEAD_SEC = 0.20;
    private static final double EXTRA_SPINUP_SEC = 1.50;
    private static final double TRIGGER_THRESHOLD = 0.15;
    private static final double INTAKE_POWER = 0.5;
    private static final double FEEDER_POWER = 0.5;
    private static final double DRIVE_SCALE = 0.98;
    // Provisional per-motor current limits for REV HD Hex drive motors.
    private static final double DRIVE_HIGH_AMPS = 5.0;
    private static final double DRIVE_RECOVER_AMPS = 3.5;
    private static final double DRIVE_OVERLOAD_SEC = 0.35;
    private static final double DRIVE_RECOVERY_SEC = 0.50;
    private static final double DRIVE_LIMITED_POWER = 0.35;
    private static final double DRIVE_RAMP_PER_SEC = 5.0;
    private final DriveProtection rightProtection = new DriveProtection();
    private final DriveProtection leftProtection = new DriveProtection();
    private long lastDriveNanos = 0;

    private static final class DriveProtection {
        double power = 0, amps = 0, highTime = 0, recoveryTime = 0;
        boolean limited = false, tripped = false;
        double apply(DcMotorEx motor, double target, double dt) {
            amps = motor.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
            if (amps >= DRIVE_HIGH_AMPS) highTime += dt;
            else highTime = 0;
            if (highTime >= DRIVE_OVERLOAD_SEC) limited = true;
            if (limited && amps <= DRIVE_RECOVER_AMPS && Math.abs(target) < 0.05) {
                recoveryTime += dt;
                if (recoveryTime >= DRIVE_RECOVERY_SEC) {
                    limited = false; tripped = false; highTime = 0; recoveryTime = 0;
                }
            } else recoveryTime = 0;
            if (limited) target = Math.max(-DRIVE_LIMITED_POWER, Math.min(DRIVE_LIMITED_POWER, target));
            // Stop immediately on release; ramp acceleration and reversal.
            if (Math.abs(target) < 0.02) power = 0;
            else {
                if (power * target < 0) target = 0;
                double step = DRIVE_RAMP_PER_SEC * dt;
                power += Math.max(-step, Math.min(step, target - power));
            }
            if (limited) power = Math.max(-DRIVE_LIMITED_POWER, Math.min(DRIVE_LIMITED_POWER, power));
            // Persistent overload even at reduced power: stop until released.
            if (limited && highTime >= 0.75) tripped = true;
            if (tripped) power = 0;
            return power;
        }
    }

    // VISION ASSIST SETTINGS. Leave SHOOTING_DISTANCE_IN at 0 until you
    // measure the best camera-to-tag distance with real practice shots.
    // Example after testing: set to your measured best distance in inches.
    private static final double SHOOTING_DISTANCE_IN = 0.0;
    private static final double SHOOTING_DISTANCE_TOLERANCE_IN = 3.0;
    private static final double MAX_ALIGNMENT_BEARING_DEG = 3.0;

    // Add the AprilTag ID(s) belonging to the RED goal after confirming them
    // from Driver Station telemetry. Do not guess these IDs.
    private static final int[] RED_GOAL_TAG_IDS = {};
    private static final String RED_GOAL_NAME_KEYWORD = "red";

    // IMU mounting orientation copied from RobotHardware.java.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    private DcMotorEx rightDrive;
    private DcMotorEx leftDrive;
    private DcMotorEx launcher;
    private DcMotorEx intake;
    private CRServo feeder;
    private Servo pusher; // Optional: robot still runs if this servo is not configured.
    private IMU imu;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private boolean pusherOut = false;
    private boolean lastDpadUp = false;
    private boolean lastX = false;
    private boolean launchReady = false;
    private boolean initialSpinupComplete = false;
    private double spinupReadySince = -1.0;
    private double feederStart = -1.0;
    private double intakeStart = -1.0;
    private String mechanismStatus = "IDLE";

    private AprilTagDetection bestRedGoalDetection = null;
    private int visibleDetectionCount = 0;

    @Override
    public void runOpMode() {
        try {
            initializeRobot();
            initializeAprilTags();

            telemetry.addLine("BIOBUZZ READY");
            telemetry.addLine("Split Arcade: left stick Y = drive, right stick X = turn");
            telemetry.addLine("L1 = reverse intake | L2 = continuous intake | R2 = automatic launch");
            telemetry.addLine("D-pad up = Wall-E toggle | X = reset encoders + heading");
            telemetry.addLine("Vision assist: detects RED goal tag; R2 controls automatic launching.");
            telemetry.addData("Camera", visionPortal == null ? "NOT AVAILABLE" : "READY");
            telemetry.addLine("Lift drive wheels off the ground for the first test.");
            telemetry.update();

            waitForStart();

            while (opModeIsActive()) {
                updateDrive();
                updateMechanisms();
                updateAprilTagTelemetry();
                updateRobotTelemetry();
                telemetry.update();

                idle();
            }
        } finally {
            // Stop motors and close the camera even if the OpMode is interrupted.
            stopRobot();
            if (visionPortal != null) {
                visionPortal.close();
                visionPortal = null;
            }
        }
    }

    private void initializeRobot() {
        // Enable automatic bulk caching, as in the original RobotHardware class.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Keep the original RobotHardware mapping and motor directions.
        rightDrive = hardwareMap.get(DcMotorEx.class, RIGHT_DRIVE_NAME);
        leftDrive  = hardwareMap.get(DcMotorEx.class, LEFT_DRIVE_NAME);
        feeder     = hardwareMap.get(CRServo.class, FEEDER_NAME);
        launcher   = hardwareMap.get(DcMotorEx.class, LAUNCHER_NAME);
        intake     = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        pusher     = hardwareMap.tryGet(Servo.class, PUSHER_NAME);

        rightDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        feeder.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx motor : new DcMotorEx[]{rightDrive, leftDrive}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        if (pusher != null) {
            pusher.setPosition(PUSHER_RETRACTED);
        }

        imu = hardwareMap.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(HUB_LOGO_DIRECTION, HUB_USB_DIRECTION)));
        imu.resetYaw();
    }

    private void initializeAprilTags() {
        try {
            WebcamName webcam = hardwareMap.tryGet(WebcamName.class, WEBCAM_NAME);
            if (webcam == null) {
                telemetry.addLine("Camera not configured as 'Webcam 1'; driving will still work.");
                return;
            }

            aprilTag = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();

            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .addProcessor(aprilTag)
                    .build();
        } catch (Exception cameraError) {
            // A camera/configuration issue should not prevent manual driving.
            visionPortal = null;
            aprilTag = null;
            telemetry.addData("Camera initialization error", cameraError.getMessage());
        }
    }

    private void updateDrive() {
        // FTC gamepad Y is negative when pushed forward, so invert it.
        double forward = -gamepad1.left_stick_y;
        double turn = gamepad1.right_stick_x;

        // Split Arcade mix. Normalize so neither side exceeds +/-1.
        double leftPower = forward + turn;
        double rightPower = forward - turn;
        double maxMagnitude = Math.max(1.0,
                Math.max(Math.abs(leftPower), Math.abs(rightPower)));

        leftPower = (leftPower / maxMagnitude) * DRIVE_SCALE;
        rightPower = (rightPower / maxMagnitude) * DRIVE_SCALE;

        // Preserve the physical-side mapping from RobotHardware.arcadeDrive().
        long now = System.nanoTime();
        double dt = lastDriveNanos == 0 ? 0.02 : Math.min(0.10, (now - lastDriveNanos) * 1e-9);
        lastDriveNanos = now;
        rightDrive.setPower(rightProtection.apply(rightDrive, leftPower, dt));
        leftDrive.setPower(leftProtection.apply(leftDrive, rightPower, dt));
        telemetry.addData("Drive current L/R (A)", "%.1f / %.1f", rightProtection.amps, leftProtection.amps);
        telemetry.addData("Drive protection", rightProtection.limited || leftProtection.limited
                ? "LIMITED - release sticks to reset" : "98% MAX");
    }

    private void updateMechanisms() {
        double now = getRuntime();
        boolean shooting = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean collecting = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        boolean reversing = gamepad1.left_bumper;
        boolean runIntake = false;
        double rpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

        // R2 has priority: never push pollen into a slow flywheel.
        if (shooting) {
            launcher.setVelocity(LAUNCHER_TARGET_TICKS_PER_SECOND);
            if (rpm < MIN_RPM) launchReady = false;
            if (rpm >= SPINUP_RPM) launchReady = true;
            // One additional 1.5-second spin-up per R2 hold, starting only
            // after the existing RPM-ready condition. Reset if RPM falls
            // below its existing minimum before the initial delay finishes.
            if (!initialSpinupComplete) {
                if (!launchReady) {
                    spinupReadySince = -1.0;
                } else {
                    if (spinupReadySince < 0.0) spinupReadySince = now;
                    if (now - spinupReadySince >= EXTRA_SPINUP_SEC)
                        initialSpinupComplete = true;
                }
            }
            if (launchReady && initialSpinupComplete) {
                if (feederStart < 0.0) {
                    feederStart = now;
                    intakeStart = -1.0;
                }
                feeder.setPower(FEEDER_POWER);
                runIntake = now - feederStart >= FEEDER_LEAD_SEC;
                mechanismStatus = runIntake ? "LAUNCHING" : "FEEDER LEAD";
            } else {
                feeder.setPower(0.0);
                feederStart = -1.0;
                mechanismStatus = launchReady && !initialSpinupComplete
                        ? "EXTRA 1.5s SPIN-UP" : "SPINNING UP / RECOVERING";
            }
        } else {
            launcher.setPower(0.0);
            feeder.setPower(0.0);
            launchReady = false;
            initialSpinupComplete = false;
            spinupReadySince = -1.0;
            feederStart = -1.0;
            runIntake = collecting;
            mechanismStatus = reversing ? "REVERSE INTAKE" : collecting ? "COLLECTING" : "IDLE";
        }

        // AutoWCV1 collectRow uses continuous intake at RobotHardware.INTAKE_POWER.
        // Keep the original V2 pulse timing exclusively for launching.
        if (!shooting && reversing) {
            // L1 is exactly the opposite of L2, using the same power.
            // Reverse wins if both intake buttons are held; R2 retains priority.
            intake.setPower(-RobotHardware.INTAKE_POWER);
            intakeStart = -1.0;
        } else if (!shooting && collecting) {
            intake.setPower(RobotHardware.INTAKE_POWER);
            intakeStart = -1.0;
        } else if (runIntake) {
            if (intakeStart < 0.0) intakeStart = now;
            double phase = (now - intakeStart) % (INTAKE_PULSE_SEC + INTAKE_REST_SEC);
            intake.setPower(phase < INTAKE_PULSE_SEC ? INTAKE_POWER : 0.0);
        } else {
            intake.setPower(0.0);
            intakeStart = -1.0;
        }

        // Toggle Wall-E once per button press, not continuously while held.
        if (gamepad1.dpad_up && !lastDpadUp) {
            pusherOut = !pusherOut;
            if (pusher != null) {
                pusher.setPosition(pusherOut ? PUSHER_EXTENDED : PUSHER_RETRACTED);
            }
        }
        lastDpadUp = gamepad1.dpad_up;

        // Reset only on the initial X press; holding X will not repeatedly reset encoders.
        if (gamepad1.x && !lastX) {
            resetDriveEncoders();
            imu.resetYaw();
        }
        lastX = gamepad1.x;
    }

    private void resetDriveEncoders() {
        for (DcMotorEx motor : new DcMotorEx[]{rightDrive, leftDrive}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private void updateAprilTagTelemetry() {
        bestRedGoalDetection = null;
        visibleDetectionCount = 0;

        if (aprilTag == null) {
            telemetry.addLine("Vision: CAMERA / APRILTAG PROCESSOR UNAVAILABLE");
            telemetry.addLine("Check Robot Configuration name: Webcam 1");
            return;
        }

        List<AprilTagDetection> detections = aprilTag.getDetections();
        visibleDetectionCount = detections.size();
        telemetry.addData("AprilTags visible", visibleDetectionCount);

        // Show IDs and names for every visible tag. This helps identify the
        // correct RED-goal ID before adding it to RED_GOAL_TAG_IDS above.
        for (AprilTagDetection detection : detections) {
            int tagId = getDetectionId(detection);
            String tagName = getDetectionName(detection);
            telemetry.addData("Visible tag", "ID %d | %s", tagId, tagName);

            if (isRedGoalTag(tagId, tagName) && detection.ftcPose != null) {
                if (bestRedGoalDetection == null
                        || detection.ftcPose.range < bestRedGoalDetection.ftcPose.range) {
                    bestRedGoalDetection = detection;
                }
            }
        }

        if (bestRedGoalDetection == null) {
            telemetry.addLine("RED GOAL: NOT IDENTIFIED");
            if (detections.isEmpty()) {
                telemetry.addLine("Aim the front Logitech webcam at the goal AprilTags.");
            } else {
                telemetry.addLine("If the red goal is visible, add its ID to RED_GOAL_TAG_IDS.");
                telemetry.addLine("Do not assume a tag is red until its ID is confirmed.");
            }
            telemetry.addLine("SHOOTING ASSIST: WAITING FOR RED-GOAL TAG");
            return;
        }

        double rangeInches = bestRedGoalDetection.ftcPose.range;
        double bearingDegrees = bestRedGoalDetection.ftcPose.bearing;
        telemetry.addLine("--- RED GOAL TRACKED ---");
        telemetry.addData("Red goal distance (in)", "%.1f", rangeInches);
        telemetry.addData("Red goal bearing (deg)", "%.1f", bearingDegrees);
        telemetry.addData("Red goal left/right X (in)", "%.1f", bestRedGoalDetection.ftcPose.x);
        telemetry.addData("Red goal forward Y (in)", "%.1f", bestRedGoalDetection.ftcPose.y);

        String alignmentStatus = Math.abs(bearingDegrees) <= MAX_ALIGNMENT_BEARING_DEG
                ? "ALIGNED" : "ALIGN WITH GOAL";
        telemetry.addData("Alignment", alignmentStatus);

        if (SHOOTING_DISTANCE_IN <= 0.0) {
            telemetry.addLine("SHOOTING DISTANCE: NOT CALIBRATED");
            telemetry.addLine("Set SHOOTING_DISTANCE_IN after measuring successful shots.");
            telemetry.addLine("R2 controls automatic launching.");
            return;
        }

        double distanceError = rangeInches - SHOOTING_DISTANCE_IN;
        String distanceStatus;
        if (distanceError > SHOOTING_DISTANCE_TOLERANCE_IN) {
            distanceStatus = "TOO FAR - MOVE CLOSER";
        } else if (distanceError < -SHOOTING_DISTANCE_TOLERANCE_IN) {
            distanceStatus = "TOO CLOSE - BACK UP";
        } else {
            distanceStatus = "IN SHOOTING RANGE";
        }
        telemetry.addData("Distance recommendation", distanceStatus);

        if ("IN SHOOTING RANGE".equals(distanceStatus)
                && "ALIGNED".equals(alignmentStatus)) {
            telemetry.addLine("*** READY TO SHOOT (DRIVER CONFIRMS) ***");
        } else {
            telemetry.addLine("SHOOTING ASSIST: ADJUST POSITION");
        }
    }

    private int getDetectionId(AprilTagDetection detection) {
        if (detection instanceof AprilTagSingleDetection) {
            return ((AprilTagSingleDetection) detection).id;
        }
        return -1; // Clusters may not have one individual tag ID.
    }

    private String getDetectionName(AprilTagDetection detection) {
        String name = "Unknown";
        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            if (single.metadata != null && single.metadata.name != null) {
                name = single.metadata.name;
            }
        } else if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata != null && cluster.metadata.name != null) {
                name = cluster.metadata.name;
            }
        }
        return name;
    }

    private boolean isRedGoalTag(int tagId, String tagName) {
        if (tagName != null
                && tagName.toLowerCase(Locale.ROOT).contains(RED_GOAL_NAME_KEYWORD)) {
            return true;
        }
        for (int configuredId : RED_GOAL_TAG_IDS) {
            if (tagId == configuredId) {
                return true;
            }
        }
        return false;
    }

    private void updateRobotTelemetry() {
        int leftTicks = rightDrive.getCurrentPosition();
        int rightTicks = leftDrive.getCurrentPosition();

        telemetry.addData("Physical left drive ticks", leftTicks);
        telemetry.addData("Physical right drive ticks", rightTicks);
        telemetry.addData("Average ticks/in (48-in reference)",
                "%.1f", (leftTicks + rightTicks) / 2.0 / 48.0);
        telemetry.addData("Feeder", "CR Servo (no encoder ticks)");
        telemetry.addData("Pollen pusher",
                pusher != null
                        ? String.format("position %.2f", pusher.getPosition())
                        : "NOT FOUND - configure a Servo named '" + PUSHER_NAME + "'");
        telemetry.addData("Launcher velocity (ticks/s)", "%.0f", launcher.getVelocity());
        telemetry.addData("Launcher RPM", "%.0f / %.0f", launcher.getVelocity() * 60.0 / TICKS_PER_REV, TARGET_RPM);
        telemetry.addData("Mechanism", mechanismStatus);
        telemetry.addData("Heading (deg)", "%.1f",
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
    }

    private void stopRobot() {
        if (rightDrive != null) rightDrive.setPower(0);
        if (leftDrive != null) leftDrive.setPower(0);
        if (intake != null) intake.setPower(0);
        if (feeder != null) feeder.setPower(0);
        if (launcher != null) launcher.setPower(0);
    }
}
