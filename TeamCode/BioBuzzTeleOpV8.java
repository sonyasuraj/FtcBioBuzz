package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;
import java.util.Arrays;

/**
 * BIOBUZZ TeleOp V8: V5 manual driving and mechanisms plus V13 Limelight Cross assist with range correction.
 * Select RED or BLUE in the Driver Station TeleOp menu before INIT.
 * Cross (bottom face button; gamepad1.a): aim, correct range, re-aim and launch.
 * Cross again, drive sticks, R2, L1, L2, or Y: cancel immediately.
 * Y resets drive encoders and IMU yaw.
 * Manual R2 (2700 RPM), L1/L2 and 98% drive protection retained.
 * Wall-E is completely disabled, like V13 autonomous: no mapping or commands.
 * Keep Wall-E physically secured upright before INIT; software sends no holding position.
 * Allow a clear travel path: the camera/launcher face the rear of the robot.
 * No autonomous perimeter retreat or parking; bounded assisted range correction only.
 */
public abstract class BioBuzzTeleOpV8 extends LinearOpMode {

    private enum Alliance {
        RED(30,34), BLUE(38,42);
        final int[] groups;
        Alliance(int a,int b){ groups=new int[]{a,b}; }
        String range(){return groups[0]+"-"+(groups[1]+3);}
    }

    private final Alliance alliance;
    private BioBuzzTeleOpV8(Alliance alliance){this.alliance=alliance;}

    public static final class Red extends BioBuzzTeleOpV8 {
        public Red(){super(Alliance.RED);}
    }
    public static final class Blue extends BioBuzzTeleOpV8 {
        public Blue(){super(Alliance.BLUE);}
    }

    // Same explicit SDK registration pattern as the user's V13 autonomous.
    @OpModeRegistrar
    public static void registerTeleOps(OpModeManager manager){
        manager.register(new OpModeMeta.Builder().setName("BIOBUZZ TeleOp V8 - RED")
                .setGroup("BIOBUZZ").setFlavor(OpModeMeta.Flavor.TELEOP).build(),Red.class);
        manager.register(new OpModeMeta.Builder().setName("BIOBUZZ TeleOp V8 - BLUE")
                .setGroup("BIOBUZZ").setFlavor(OpModeMeta.Flavor.TELEOP).build(),Blue.class);
    }

    // Driver Hub configuration names (copied from RobotHardware.java).
    private static final String LEFT_DRIVE_NAME  = "leftDrive";
    private static final String RIGHT_DRIVE_NAME = "rightDrive";
    private static final String FEEDER_NAME      = "feeder";
    private static final String LAUNCHER_NAME    = "launcher";
    private static final String INTAKE_NAME      = "intake";
    private static final String IMU_NAME         = "imu";
    private static final String LIMELIGHT_NAME = "limelight";

    // Mechanism settings copied from RobotHardware.java / RobotTest.java.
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
    private static final double MANUAL_COLLECT_POWER = 1.0;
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

    // V13 assisted-shot calibration, separate from the working V5 manual R2.
    private static final int PIPELINE = 0;
    private static final double MANUAL_OVERRIDE = 0.15;
    private static final double ASSIST_INTAKE_POWER = 1.0;
    private static final double ASSIST_FEEDER_POWER = 1.0;
    private static final double[] TAG_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

    // Same mounting constants and turn sign as the earlier LL autonomous.
    private static final double CAMERA_HEIGHT_IN = 9.5;
    private static final double TAG_HEIGHT_IN = 50.0;
    private static final double PITCH_UP_DEG = 31.0;
    // Calibrated starting estimate from the successful V13 shot at ty=5.39 deg.
    // Horizontal camera-to-tag distance, NOT distance from the bumper.
    // Adjust this ONE constant after an actual range/shot test if needed.
    private static final double TARGET_SHOT_RANGE_IN = 55.0;
    private static final double SHOT_RANGE_TOL_IN = 4.0;
    private static final double RANGE_STOP_TOL_IN = 2.0;
    private static final double RANGE_MIN_POWER = 0.25;
    private static final double RANGE_MAX_POWER = 0.36;
    private static final double RANGE_MAX_TRAVEL_IN = 36.0;
    private static final double RANGE_SETTLE_SEC = 0.25;
    private static final double RANGE_STALL_SEC = 0.90;
    private static final double RANGE_DRIVE_AIM_TOL_DEG = 3.0;
    // Same encoder conversion as RobotHardware (28 ticks/rev, 3.61x5.23, 90mm).
    private static final double RANGE_TICKS_PER_INCH =
            28.0 * 3.61 * 5.23 / (Math.PI * 3.54);
    private static final double AIM_OFFSET_DEG = 0.0;
    private static final double AIM_TOL_DEG = 1.5;
    private static final double FEED_AIM_TOL_DEG = 2.0;
    private static final double TURN_SIGN = 1.0;
    private static final double TURN_KP = 0.025;
    private static final double MIN_TURN_POWER = 0.12;
    private static final double MAX_TURN_POWER = 0.25;
    // Turn in place relative to the heading when Cross was pressed.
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
    private static final double MAX_FRAME_AGE_MS = 225.0;
    private static final double MAX_NEW_FRAME_GAP_SEC = 0.25;
    private static final double LOCK_SEC = 0.20;
    private static final int LOCK_FRAMES = 3;

    // Trial trim: 50 RPM lower than working V2 for the six-inch closer shot.
    // Retain the working 2500 RPM launch setting; no controller trim.
    private static final double ASSIST_RPM = 2500.0;
    private static final double RPM_LOW_TOL = 100.0, RPM_HIGH_TOL = 50.0;
    private static final double RECOVERY_RPM_HIGH_TOL = 85.0;
    private static final double RPM_STABLE_SEC = 0.15;

    private static final double AIM_TIMEOUT_SEC = 15.0;
    private static final int TARGET_COUNT = 3;
    private static final double FEED_TIMEOUT_SEC = 12.0;
    // A stuck/missing passage sensor cannot confirm three shots. Allow a
    // bounded attempt at feeding the loaded pollen, then return driver control.
    private static final double UNCONFIRMED_VOLLEY_SEC = 10.0;
    private static final double SENSOR_STUCK_SEC = 2.0;
    private static final double SENSOR_STUCK_SPAN_CM = 0.04;
    private static final double RECOVERY_SEC = 0.75;
    private static final double ASSIST_FEEDER_LEAD_SEC = 0.20;
    private static final double ASSIST_INTAKE_PULSE_SEC = 0.40;
    private static final double ASSIST_INTAKE_REST_SEC = 0.50;
    private static final double SENSOR_THRESHOLD_CM = 6.0;
    private static final double HYSTERESIS_CM = 0.30;
    private static final double DEBOUNCE_SEC = 0.025;
    private static final double PASSAGE_COAST_SEC = 0.35;
    private static final double CLEAR_FEED_SEC = 0.35;
    private static final double FINAL_FLYWHEEL_SEC = 0.30;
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
    private IMU imu;

    private Limelight3A limelight;
    private RevColorSensorV3 sensor;
    private boolean freshCameraFrame;
    private double lastCameraStamp=Double.NaN,lastCameraFrameAt=-1;
    private String cameraStatus = "NOT INITIALIZED";
    private String visibleIds = "NONE", detectionStatus = "WAITING";
    private String assistStatus = "READY - press Cross";
    private String pollenSensorStatus = "NOT CHECKED";
    private int passageCount = 0;
    private double lastSensorCm = Double.NaN;
    private Aim latestAim;
    private AssistShot assist;
    private boolean lastY = false;

    private boolean lastCross = false;
    private boolean launchReady = false;
    private boolean initialSpinupComplete = false;
    private double spinupReadySince = -1.0;
    private double feederStart = -1.0;
    private double intakeStart = -1.0;
    private String mechanismStatus = "IDLE";


    @Override
    public void runOpMode() {
        try {
            initializeRobot();
            initializeLimelight();

            telemetry.addLine("BIOBUZZ V8 READY");
            telemetry.addData("Alliance",alliance + " (AprilTags " + alliance.range() + ")");
            telemetry.addLine("Split Arcade: left stick Y = drive, right stick X = turn");
            telemetry.addLine("L1 reverse | L2 intake | R2 manual launch | Cross (bottom X) assisted volley");
            telemetry.addLine("Cross again or manual input cancels assist; Y resets drive heading");
            telemetry.addLine("Wall-E disabled. Keep it physically upright; D-pad up has no action.");
            telemetry.addData("Limelight",cameraStatus);
            telemetry.addLine("Keep the path clear for automatic range correction and turning.");
            telemetry.update();

            waitForStart();
            // Do not arm by a button held down before START.
            lastCross=gamepad1.a;
            lastY=gamepad1.y;
            double nextReport=0;
            while(opModeIsActive()){
                double now=getRuntime();
                updateControls(now);
                // Keep control responsive and avoid flooding the Driver Hub.
                if(now>=nextReport){
                    if(assist==null) latestAim=readAim(0);
                    reportAssist();
                    updateRobotTelemetry();
                    telemetry.update();
                    nextReport=now+0.10;
                }
                // Match V13's roughly 10 ms sampling during the assist,
                // while preserving V5's normal manual-driver loop.
                if(assist!=null)sleep(10);else idle();
            }
        } finally {
            stopRobot();
            if(limelight!=null){
                try{limelight.stop();}catch(RuntimeException ignored){}
                limelight=null;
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

        // Wall-E is deliberately not mapped or commanded, as in V13.
        imu = hardwareMap.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(HUB_LOGO_DIRECTION, HUB_USB_DIRECTION)));
        imu.resetYaw();
    }

    private void initializeLimelight() {
        try{
            limelight=hardwareMap.tryGet(Limelight3A.class,LIMELIGHT_NAME);
            if(limelight==null){cameraStatus="MISSING - configure limelight";return;}
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(PIPELINE);
            limelight.start();
            cameraStatus="READY - AprilTag pipeline 0";
        }catch(RuntimeException e){
            cameraStatus="UNAVAILABLE: "+e.getClass().getSimpleName();
            if(limelight!=null)try{limelight.stop();}catch(RuntimeException ignored){}
            limelight=null; // Manual V5 controls remain available.
        }
        try{sensor=hardwareMap.tryGet(RevColorSensorV3.class,"pollenSensor");}
        catch(RuntimeException ignored){sensor=null;}
    }

    private double heading(){return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);}
    private double rpm(){return Math.abs(launcher.getVelocity())*60.0/TICKS_PER_REV;}
    private double sensorCm(){
        if(sensor==null)return Double.NaN;
        try{return sensor.getDistance(DistanceUnit.CM);}
        catch(RuntimeException e){sensor=null;return Double.NaN;}
    }

    private boolean manualOverride(){
        return Math.abs(gamepad1.left_stick_y)>MANUAL_OVERRIDE
                || Math.abs(gamepad1.right_stick_x)>MANUAL_OVERRIDE
                || gamepad1.right_trigger>TRIGGER_THRESHOLD
                || gamepad1.left_trigger>TRIGGER_THRESHOLD || gamepad1.left_bumper
                || gamepad1.y;
    }

    private void resetManualLaunch(){
        launchReady=false;initialSpinupComplete=false;
        spinupReadySince=feederStart=intakeStart=-1;
    }
    private void stopTransport(){intake.setPower(0);feeder.setPower(0);}
    private void stopAssistDrive(){commandDrive(0,0,1.0);}
    private void finishAssist(String reason){
        assist=null;
        stopAssistDrive();
        stopTransport();
        launcher.setPower(0);
        resetManualLaunch();
        assistStatus=reason;
        mechanismStatus="IDLE";
    }

    private void updateControls(double now){
        boolean crossEdge=gamepad1.a&&!lastCross;
        boolean yEdge=gamepad1.y&&!lastY;
        lastCross=gamepad1.a;lastY=gamepad1.y;
        boolean manual=manualOverride();

        if(assist!=null&&(crossEdge||manual))
            finishAssist(crossEdge?"CANCELLED - CROSS":"CANCELLED - manual override");
        else if(assist==null&&crossEdge){
            if(manual) assistStatus="RELEASE MANUAL CONTROLS THEN PRESS CROSS";
            else if(limelight==null) assistStatus="NO LIMELIGHT - manual R2 available";
            else if(!Double.isFinite(heading())) assistStatus="INVALID IMU";
            else if(rightProtection.tripped||leftProtection.tripped
                    ||rightProtection.limited||leftProtection.limited)
                assistStatus="DRIVE PROTECTION - release sticks, then press Cross";
            else{
                stopAssistDrive(); stopTransport();launcher.setPower(0);resetManualLaunch();
                passageCount=0;pollenSensorStatus="MONITORING";lastSensorCm=Double.NaN;
                lastCameraStamp=Double.NaN;lastCameraFrameAt=-1;
                assist=new AssistShot(now,heading());
                assistStatus="ALIGNING TO "+alliance;
            }
        }

        if(assist!=null){
            // Never let a manual mechanism command compete with the Cross state machine.
            try{assist.tick(now);}
            catch(RuntimeException e){finishAssist("ASSIST ERROR: "+e.getClass().getSimpleName());}
            if(assist!=null&&(rightProtection.tripped||leftProtection.tripped
                    ||rightProtection.limited||leftProtection.limited))
                finishAssist("CANCELLED - drive protection");
        }else{
            if(yEdge){resetDriveEncoders();imu.resetYaw();}
            updateDrive();
            updateMechanisms();
        }
    }

    private void updateDrive() {
        commandDrive(-gamepad1.left_stick_y,gamepad1.right_stick_x,DRIVE_SCALE);
    }

    // Same split-arcade physical mapping, current cap and acceleration ramp
    // as V5; the assist also goes through this protected motor command path.
    private void commandDrive(double forward,double turn,double scale) {
        double leftPower=forward+turn,rightPower=forward-turn;
        double maxMagnitude=Math.max(1.0,Math.max(Math.abs(leftPower),Math.abs(rightPower)));
        leftPower=(leftPower/maxMagnitude)*scale;
        rightPower=(rightPower/maxMagnitude)*scale;
        long now=System.nanoTime();
        double dt=lastDriveNanos==0?0.02:Math.max(0,Math.min(0.10,(now-lastDriveNanos)*1e-9));
        lastDriveNanos=now;
        rightDrive.setPower(rightProtection.apply(rightDrive,leftPower,dt));
        leftDrive.setPower(leftProtection.apply(leftDrive,rightPower,dt));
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

        // Preserve V5 continuous manual intake at 1.0 power.
        // Keep the original V2 pulse timing exclusively for launching.
        if (!shooting && reversing) {
            // L1 is exactly the opposite of L2, using the same power.
            // Reverse wins if both intake buttons are held; R2 retains priority.
            intake.setPower(-MANUAL_COLLECT_POWER);
            intakeStart = -1.0;
        } else if (!shooting && collecting) {
            intake.setPower(MANUAL_COLLECT_POWER);
            intakeStart = -1.0;
        } else if (runIntake) {
            if (intakeStart < 0.0) intakeStart = now;
            double phase = (now - intakeStart) % (INTAKE_PULSE_SEC + INTAKE_REST_SEC);
            intake.setPower(phase < INTAKE_PULSE_SEC ? INTAKE_POWER : 0.0);
        } else {
            intake.setPower(0.0);
            intakeStart = -1.0;
        }

    }

    private void resetDriveEncoders() {
        for (DcMotorEx motor : new DcMotorEx[]{rightDrive, leftDrive}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private static final class Aim {
        final int group, count;
        final double tx, ty, timestamp;
        final String method;
        Aim(int group, int count, double tx, double ty, double timestamp, String method) {
            this.group = group; this.count = count; this.tx = tx; this.ty = ty;
            this.timestamp = timestamp; this.method = method;
        }
    }

    // Limelight's vertical angle is relative to its tilted optical axis.
    // The camera is aimed up at the scoring tag: height difference / tan(elevation).
    private static double shotRange(Aim aim) {
        if (aim == null) return Double.NaN;
        double elevation = PITCH_UP_DEG + aim.ty;
        if (!Double.isFinite(elevation) || elevation <= 5.0 || elevation >= 75.0)
            return Double.NaN;
        double inches = (TAG_HEIGHT_IN - CAMERA_HEIGHT_IN)
                / Math.tan(Math.toRadians(elevation));
        return Double.isFinite(inches) && inches >= 18.0 && inches <= 130.0
                ? inches : Double.NaN;
    }

    // Require three distinct stationary camera frames from the same tag group.
    private static final class RangeWindow {
        final double[] samples = new double[3];
        int count, index, group;
        double stamp = Double.NaN;
        void reset() { count = index = group = 0; stamp = Double.NaN; }
        void add(Aim aim, double inches) {
            if (!Double.isFinite(inches)) { reset(); return; }
            if (group != aim.group || (count > 0 && aim.timestamp < stamp)) reset();
            if (count > 0 && aim.timestamp == stamp) return;
            group = aim.group; stamp = aim.timestamp;
            samples[index] = inches; index = (index + 1) % samples.length;
            count = Math.min(count + 1, samples.length);
        }
        boolean ready() {
            if (count < samples.length) return false;
            double lo = Math.min(samples[0], Math.min(samples[1], samples[2]));
            double hi = Math.max(samples[0], Math.max(samples[1], samples[2]));
            return hi - lo <= 5.0;
        }
        double median() {
            double[] sorted = samples.clone();
            Arrays.sort(sorted);
            return sorted[1];
        }
        boolean inRange() {
            if (!ready()) return false;
            for (double sample : samples)
                if (Math.abs(sample - TARGET_SHOT_RANGE_IN) > SHOT_RANGE_TOL_IN)
                    return false;
            return true;
        }
    }

    private static double wrap(double angle) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(angle)),
                                         Math.cos(Math.toRadians(angle))));
    }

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
        try{return readAimUnchecked(requiredGroup);}
        catch(RuntimeException e){
            freshCameraFrame=false;detectionStatus="LIMELIGHT READ ERROR";visibleIds="NONE";return null;
        }
    }

    private Aim readAimUnchecked(int requiredGroup) {
        visibleIds = "NONE";
        detectionStatus = "NO CAMERA FRAME";
        freshCameraFrame=false;
        if(limelight==null){detectionStatus="LIMELIGHT NOT AVAILABLE";return null;}
        LLResult result;
        try{result=limelight.getLatestResult();}
        catch(RuntimeException e){detectionStatus="LIMELIGHT READ ERROR";return null;}
        if (result == null) return null;
        double age = result.getStaleness(), timestamp = result.getTimestamp();
        if (!Double.isFinite(age) || age < 0 || age > MAX_FRAME_AGE_MS
                || !Double.isFinite(timestamp)) {
            detectionStatus = "STALE CAMERA FRAME";
            return null;
        }

        // Verify the camera timestamp advances even when no tag is visible.
        // A frozen empty result cannot authorize an ongoing search turn.
        double now=getRuntime();
        if(!Double.isFinite(lastCameraStamp)||timestamp>lastCameraStamp){
            lastCameraStamp=timestamp;lastCameraFrameAt=now;
        }
        if(timestamp<lastCameraStamp||now-lastCameraFrameAt>MAX_NEW_FRAME_GAP_SEC){
            detectionStatus="FROZEN LIMELIGHT FRAME";return null;
        }
        freshCameraFrame=true;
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
                    || aim.timestamp < lastStamp || now - lastFrameTime > MAX_NEW_FRAME_GAP_SEC)) reset();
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
            if (aim.timestamp < lastStamp || now-lastNewFrameAt > MAX_NEW_FRAME_GAP_SEC) return null;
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
        // sweep to the heading at the initial Cross press. Pause at waypoints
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
                stopAssistDrive();
                return "WAITING FOR FRESH HIVE TAG";
            }

            double target = searchSign*SEARCH_OFFSETS_DEG[searchLeg];
            double remaining = target-offset;
            if (Math.abs(remaining) <= SEARCH_TOL_DEG) {
                stopAssistDrive();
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
            commandDrive(0,power,1.0);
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
        // the 1.5-degree tolerance, frame count and stationary IMU.
        boolean stationaryReady(double now, double heading) {
            resetCoarse();
            if (pulsing) {
                finishPulse(now, heading);
                return false;
            }
            stopAssistDrive();
            return now >= settleUntil;
        }

        private void finishPulse(double now, double heading) {
            stopAssistDrive();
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
                commandDrive(0,pulsePower,1.0);
                return "FINE AIM PULSE";
            }
            if (now < settleUntil) {
                stopAssistDrive();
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
                commandDrive(0,pulsePower,1.0);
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
            commandDrive(0,power,1.0);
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

    private boolean assistRpmReady(double speed,boolean recovery){
        return Double.isFinite(speed)&&speed>=ASSIST_RPM-RPM_LOW_TOL
                &&speed<=ASSIST_RPM+(recovery?RECOVERY_RPM_HIGH_TOL:RPM_HIGH_TOL);
    }

    // Cross is a nonblocking state machine, not a nested autonomous OpMode.
    // Every pass through the driver loop checks cancellation before doing work.
    private final class AssistShot {
        final double startedAt,startHeading;
        AimLock lock=new AimLock();
        AlignmentMotion motion=new AlignmentMotion();
        final PassageCounter counter=new PassageCounter();
        boolean spinning,shotPhase,volleyStarted,feeding,intakeOn,timedVolley,haveReading;
        int lockedGroup;
        double rpmSince=-1,firingHeading,shootStart,firstFeedAt=-1,lastFeedAt=-1;
        double feederSince=-1,pulseSince=-1,nextPulse,nextFeed,clearUntil=-1,finalPassageAt=-1;
        double sameReadingSince,readingAnchor=Double.NaN;
        final RangeWindow rangeWindow = new RangeWindow();
        boolean rangeMoving;
        int rangeGroup;
        double rangeDirection, rangeSettleUntil, rangeTravel, progressAt, progressTravel;
        double bestRangeError;
        double lastDrivePosition, firingPosition;

        // FTC's direction-adjusted encoder counts have the same sign for
        // straight motion. Averaging cancels an in-place turn.
        private double drivePosition() {
            return (rightDrive.getCurrentPosition() / 2.0
                    + leftDrive.getCurrentPosition() / 2.0) / RANGE_TICKS_PER_INCH;
        }
        private void stopRange(double now) {
            stopAssistDrive();
            rangeMoving = false;
            rangeSettleUntil = now + RANGE_SETTLE_SEC;
            rangeWindow.reset(); lock.reset();
        }
        private void driveRange(double inches, double now) {
            double error = TARGET_SHOT_RANGE_IN - inches;
            // Launcher and Limelight are rear-facing: positive drive moves
            // the intake forward, AWAY from the hive; negative toward it.
            double power = Range.clip(Math.abs(error) * 0.025,
                    RANGE_MIN_POWER, RANGE_MAX_POWER);
            if (now-progressAt >= 0.45) power = Math.max(power, 0.30);
            commandDrive(rangeDirection * power, 0, 1.0);
            assistStatus = rangeDirection > 0
                    ? "TOO CLOSE - MOVING FRONT AWAY FROM HIVE"
                    : "TOO FAR - MOVING BACK TOWARD HIVE";
        }

        AssistShot(double now,double heading){
            startedAt=now;startHeading=heading;
            lastDrivePosition=drivePosition();
        }

        void tick(double now){
            double h=heading();
            if(!Double.isFinite(h)){finishAssist("CANCELLED - INVALID IMU");return;}
            if(shotPhase){fireTick(now,h);return;}
            double pos=drivePosition();
            double delta=pos-lastDrivePosition;
            lastDrivePosition=pos;
            if (Math.abs(delta)>6.0) {
                finishAssist("ENCODER JUMP - STOPPED"); return;
            }
            rangeTravel+=Math.abs(delta);
            if(rangeTravel>=RANGE_MAX_TRAVEL_IN) {
                finishAssist("RANGE TRAVEL LIMIT - REPOSITION MANUALLY"); return;
            }
            if(now-startedAt>=AIM_TIMEOUT_SEC){
                finishAssist("AIM TIMEOUT - no launch");return;
            }
            if(Math.abs(wrap(h-startHeading))>MAX_TURN_DEG){
                finishAssist("TURN LIMIT - reposition manually");return;
            }

            // Keep the intake and feeder off until vision + RPM lock.
            stopTransport();
            lastSensorCm=sensorCm();
            if(sensor!=null)counter.update(lastSensorCm,now,false,-1);
            Aim raw=readAim(rangeMoving?rangeGroup:0);
            Aim aim=motion.fresh(raw,now);
            latestAim=aim;
            double speed=rpm();
            if(aim==null){
                lock.reset();rangeWindow.reset();rpmSince=-1;
                if (rangeMoving) stopRange(now);
                if(spinning){launcher.setPower(0);spinning=false;}
                // Search only with an advancing, valid-age camera stream.
                // A missing or stale frame does not authorize blind turning.
                if(now<rangeSettleUntil||!freshCameraFrame||raw!=null){
                    stopAssistDrive();
                    assistStatus="WAITING FOR FRESH LIMELIGHT FRAME";
                }else{
                    assistStatus=motion.search(now,wrap(h-startHeading));
                }
            }else{
                double error=aim.tx-AIM_OFFSET_DEG;
                motion.targetSeen(error);
                if(!spinning){
                    launcher.setVelocity(ASSIST_RPM*TICKS_PER_REV/60.0);
                    spinning=true;
                }
                if(!assistRpmReady(speed,false))rpmSince=-1;
                else if(rpmSince<0)rpmSince=now;

                double inches=shotRange(aim);
                if (rangeMoving) {
                    // Never keep translating on a lost/invalid range, a changed
                    // hive, an aim drift, or after crossing the desired distance.
                    if (!Double.isFinite(inches) || aim.group != rangeGroup
                            || Math.abs(error)>RANGE_DRIVE_AIM_TOL_DEG
                            || Math.abs(TARGET_SHOT_RANGE_IN-inches)<=RANGE_STOP_TOL_IN
                            || Math.signum(TARGET_SHOT_RANGE_IN-inches)!=rangeDirection) {
                        stopRange(now);
                        assistStatus="STOPPED - RECHECKING RANGE AND AIM";
                    } else if (delta*rangeDirection < -0.15) {
                        finishAssist("RANGE ENCODER DIRECTION ERROR - STOPPED"); return;
                    } else {
                        double absError=Math.abs(TARGET_SHOT_RANGE_IN-inches);
                        bestRangeError=Math.min(bestRangeError,absError);
                        if (absError>bestRangeError+5.0) {
                            finishAssist("HIVE DISTANCE GETTING WORSE - STOPPED"); return;
                        }
                        if (rangeTravel-progressTravel>=0.25) {
                            progressTravel=rangeTravel;progressAt=now;
                        }
                        if (now-progressAt>=RANGE_STALL_SEC) {
                            finishAssist("RANGE DRIVE STALLED - STOPPED"); return;
                        }
                        driveRange(inches,now);
                    }
                } else if (now<rangeSettleUntil) {
                    stopAssistDrive();lock.reset();rangeWindow.reset();
                    assistStatus="SETTLING AFTER DISTANCE CORRECTION";
                } else if (Math.abs(error)>AIM_TOL_DEG) {
                    rangeWindow.reset();lock.reset();assistStatus=motion.correct(error,now,h);
                } else {
                    boolean settled=motion.stationaryReady(now,h);
                    if(!settled){lock.reset();rangeWindow.reset();}
                    boolean locked=settled&&lock.update(aim,now,h);
                    if (settled) rangeWindow.add(aim,inches);
                    boolean rpmReady=assistRpmReady(speed,false)&&rpmSince>=0
                            &&now-rpmSince>=RPM_STABLE_SEC;
                    if (!Double.isFinite(inches)) {
                        assistStatus="INVALID RANGE - NO LAUNCH";
                    } else if (!locked||!rangeWindow.ready()) {
                        assistStatus="CONFIRMING AIM AND DISTANCE";
                    } else if (Math.abs(rangeWindow.median()-TARGET_SHOT_RANGE_IN)>SHOT_RANGE_TOL_IN
                            && Math.abs(inches-TARGET_SHOT_RANGE_IN)>SHOT_RANGE_TOL_IN
                            && Math.signum(TARGET_SHOT_RANGE_IN-inches)
                            == Math.signum(TARGET_SHOT_RANGE_IN-rangeWindow.median())) {
                        rangeMoving=true;rangeGroup=aim.group;
                        rangeDirection=Math.signum(TARGET_SHOT_RANGE_IN-rangeWindow.median());
                        bestRangeError=Math.abs(TARGET_SHOT_RANGE_IN-inches);
                        progressAt=now;progressTravel=rangeTravel;
                        lock.reset();rangeWindow.reset();
                        driveRange(inches,now);
                    } else if (rangeWindow.inRange()) {
                        assistStatus="AIM + RANGE READY - WAITING FOR RPM";
                        if(rpmReady)beginVolley(now,h,aim.group);
                    } else {
                        assistStatus="WAITING FOR STABLE SHOOTING DISTANCE";
                    }
                }
            }
            mechanismStatus=assistStatus;
        }

        private void beginVolley(double now,double heading,int group){
            lockedGroup=group;firingHeading=heading;firingPosition=drivePosition();shootStart=now;
            shotPhase=true;volleyStarted=false;feeding=false;intakeOn=false;
            firstFeedAt=lastFeedAt=feederSince=pulseSince=clearUntil=finalPassageAt=-1;
            nextPulse=nextFeed=now;rpmSince=now-RPM_STABLE_SEC;
            sameReadingSince=now;readingAnchor=Double.NaN;haveReading=false;
            timedVolley=sensor==null;
            pollenSensorStatus=timedVolley?"MISSING - BOUNDED TIMED FEED":"MONITORING PASSAGES";
            assistStatus="AIM + RANGE + RPM READY";
        }

        private void reacquireBeforeFirstFeed(){
            stopTransport();stopAssistDrive();launcher.setPower(0);
            lock=new AimLock();motion=new AlignmentMotion();rangeWindow.reset();
            rpmSince=-1;lockedGroup=0;spinning=false;shotPhase=false;
            assistStatus="REACQUIRING TAG BEFORE FIRST FEED";
        }

        private void fireTick(double now,double h){
            stopAssistDrive();
            if(Math.abs(drivePosition()-firingPosition)>1.5){
                finishAssist("FIRING POSITION CHANGED - STOPPED");return;
            }
            if(Math.abs(wrap(h-firingHeading))>1.5){
                finishAssist("FIRING HEADING LOST - STOPPED");return;
            }
            if(now-shootStart>=FEED_TIMEOUT_SEC+CLEAR_FEED_SEC+FINAL_FLYWHEEL_SEC){
                finishAssist("FEED TIME LIMIT - "+passageCount+"/3 SENSOR PASSAGES");return;
            }
            // Fresh selected-alliance tag is mandatory BEFORE initial feed.
            // Once feeding starts, preserve the confirmed heading as in V13
            // because the scoring hive can tip and hide or move its tag.
            if(!volleyStarted){
                Aim aim=motion.fresh(readAim(lockedGroup),now);
                latestAim=aim;
                double inches=shotRange(aim);
                if(aim==null||Math.abs(aim.tx-AIM_OFFSET_DEG)>FEED_AIM_TOL_DEG
                        ||!Double.isFinite(inches)
                        ||Math.abs(inches-TARGET_SHOT_RANGE_IN)>SHOT_RANGE_TOL_IN){
                    if(now-startedAt<AIM_TIMEOUT_SEC)reacquireBeforeFirstFeed();
                    else finishAssist("AIM LOST BEFORE FIRST FEED");
                    return;
                }
            }else{
                detectionStatus="INITIAL "+alliance+" HIVE HEADING LOCKED";
            }

            if(feeding)lastFeedAt=now;
            double speed=rpm(),cm=sensorCm();
            lastSensorCm=cm;
            boolean recovery=firstFeedAt>=0&&now-firstFeedAt>=1.0;
            boolean speedReady=assistRpmReady(speed,recovery);
            boolean unchanged=haveReading&&(Double.compare(cm,readingAnchor)==0
                    ||(Double.isFinite(cm)&&Double.isFinite(readingAnchor)
                    &&Math.abs(cm-readingAnchor)<=SENSOR_STUCK_SPAN_CM));
            if(!unchanged){sameReadingSince=now;readingAnchor=cm;haveReading=true;}
            if(!timedVolley&&firstFeedAt>=0&&passageCount<TARGET_COUNT
                    &&(sensor==null||now-Math.max(sameReadingSince,firstFeedAt)>=SENSOR_STUCK_SEC)){
                timedVolley=true;pollenSensorStatus="UNCHANGING SENSOR - BOUNDED TIMED FEED";
            }

            if(sensor!=null&&passageCount<TARGET_COUNT
                    &&counter.update(cm,now,feeding,lastFeedAt)){
                passageCount++;pollenSensorStatus="REAL PASSAGE DETECTED";
                intake.setPower(0);intakeOn=false;rpmSince=-1;
                clearUntil=now+CLEAR_FEED_SEC;
                nextFeed=now+RECOVERY_SEC;
                nextPulse=Math.max(nextPulse,now+ASSIST_INTAKE_REST_SEC);
                if(passageCount==TARGET_COUNT)finalPassageAt=now;
            }
            if(finalPassageAt>=0){
                intake.setPower(0);intakeOn=false;
                feeding=now-finalPassageAt<CLEAR_FEED_SEC&&speedReady;
                feeder.setPower(feeding?ASSIST_FEEDER_POWER:0);
                assistStatus="CLEARING THIRD POLLEN";
                mechanismStatus=assistStatus;
                if(now-finalPassageAt>=CLEAR_FEED_SEC+FINAL_FLYWHEEL_SEC)
                    finishAssist("COMPLETE - THREE SENSOR PASSAGES; verify hive");
                return;
            }
            if(timedVolley&&firstFeedAt>=0&&now-firstFeedAt>=UNCONFIRMED_VOLLEY_SEC){
                finishAssist("TIMED VOLLEY FINISHED - "+passageCount+"/3 SENSOR PASSAGES; verify hive");
                return;
            }
            if(now-shootStart>=FEED_TIMEOUT_SEC){
                finishAssist("FEED TIME LIMIT - "+passageCount+"/3 SENSOR PASSAGES");return;
            }
            if(!speedReady)rpmSince=-1;
            else if(rpmSince<0)rpmSince=now;

            if(now<clearUntil){
                intake.setPower(0);intakeOn=false;feeding=speedReady;
                feeder.setPower(feeding?ASSIST_FEEDER_POWER:0);
                assistStatus="CLEARING POLLEN "+passageCount;
                mechanismStatus=assistStatus;
                return;
            }

            boolean enable=speedReady&&rpmSince>=0&&now-rpmSince>=RPM_STABLE_SEC&&now>=nextFeed;
            if(enable!=feeding){
                if(!enable){intake.setPower(0);if(intakeOn)nextPulse=now+ASSIST_INTAKE_REST_SEC;intakeOn=false;}
                feeder.setPower(enable?ASSIST_FEEDER_POWER:0);feeding=enable;
                if(enable){
                    feederSince=now;
                    if(firstFeedAt<0)firstFeedAt=now;
                    volleyStarted=true;
                }
            }
            if(intakeOn&&(!feeding||now-pulseSince>=ASSIST_INTAKE_PULSE_SEC)){
                intake.setPower(0);intakeOn=false;nextPulse=now+ASSIST_INTAKE_REST_SEC;
            }else if(!intakeOn&&feeding&&now>=nextPulse&&now-feederSince>=ASSIST_FEEDER_LEAD_SEC){
                intake.setPower(ASSIST_INTAKE_POWER);intakeOn=true;pulseSince=now;
            }
            assistStatus=now<nextFeed?"RECOVERING BETWEEN POLLEN":
                    feeding?"SHOOTING ASSISTED VOLLEY":"WAITING FOR RPM RECOVERY";
            mechanismStatus=assistStatus;
        }
    }

    private void reportAssist(){
        telemetry.addData("Alliance",alliance+" ("+alliance.range()+")");
        telemetry.addData("Cross assist",assistStatus);
        telemetry.addData("Controls",assist==null?"MANUAL":"ASSIST - Cross / sticks / triggers cancel");
        telemetry.addData("Limelight",limelight==null?cameraStatus:detectionStatus);
        telemetry.addData("Visible AprilTags",visibleIds);
        if(latestAim!=null){
            telemetry.addData("Selected hive tags",latestAim.group+"-"+(latestAim.group+3));
            telemetry.addData("Hive aim error (deg)","%.2f",latestAim.tx-AIM_OFFSET_DEG);
            telemetry.addData("Aim method",latestAim.method);
            double range=shotRange(latestAim);
            telemetry.addData("Hive distance (in)",Double.isFinite(range)
                    ?String.format(java.util.Locale.US,"%.1f / %.1f",range,TARGET_SHOT_RANGE_IN)
                    :"INVALID");
        }
        telemetry.addData("Shoot range (in)", "%.1f +/- %.1f (camera to tag)",
                TARGET_SHOT_RANGE_IN, SHOT_RANGE_TOL_IN);
        if(assist!=null)telemetry.addData("Range travel (in)","%.1f / %.1f",
                assist.rangeTravel,RANGE_MAX_TRAVEL_IN);
        telemetry.addData("Assist pollen passages",passageCount+" / "+TARGET_COUNT);
        telemetry.addData("Assist sensor",pollenSensorStatus);
        telemetry.addData("Pollen sensor cm","%.2f",lastSensorCm);
    }

    private void updateRobotTelemetry() {
        telemetry.addData("Drive current L/R (A)","%.1f / %.1f",rightProtection.amps,leftProtection.amps);
        telemetry.addData("Drive protection",rightProtection.limited||leftProtection.limited?
                "LIMITED - release sticks to reset":"98% MAX");
        int leftTicks = rightDrive.getCurrentPosition();
        int rightTicks = leftDrive.getCurrentPosition();

        telemetry.addData("Physical left drive ticks", leftTicks);
        telemetry.addData("Physical right drive ticks", rightTicks);
        telemetry.addData("Average ticks/in (48-in reference)",
                "%.1f", (leftTicks + rightTicks) / 2.0 / 48.0);
        telemetry.addData("Feeder", "CR Servo (no encoder ticks)");
        telemetry.addData("Pollen pusher", "DISABLED - secure upright");
        telemetry.addData("Launcher velocity (ticks/s)", "%.0f", launcher.getVelocity());
        telemetry.addData("Launcher RPM", "%.0f / %.0f", launcher.getVelocity() * 60.0 / TICKS_PER_REV, assist!=null?ASSIST_RPM:TARGET_RPM);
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
