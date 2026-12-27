package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


/**
 * Shared hardware for the BIOBUZZ robot.
 * Every OpMode creates one of these and calls init(hardwareMap).
 * Names in the "CONFIG NAMES" block must match the Robot Configuration on the Driver Hub exactly.
 * Revision notes:
 *  - Hardware names are constants, so a config mismatch is a one-line fix.
 *  - stopLauncher() now really coasts (power 0) instead of braking at velocity 0.
 *  - launcherReady() must stay in range for READY_HOLD_SEC, so the feeder no longer stutters.
 *  - Getters added so OpModes don't need to touch motors directly. The motor fields are still
 *    public so existing OpModes (TeleOp, Auto, RobotTest) compile unchanged.
 *  - Bulk caching on, for faster loop times.
 *  - V13: Wall-E disabled by default; no servo movement at INIT.
 */
public class RobotHardware {


    // ---------------- CONFIG NAMES (must match the Driver Hub configuration) ----------------
    public static final String LEFT_DRIVE_NAME  = "leftDrive";
    public static final String RIGHT_DRIVE_NAME = "rightDrive";
    public static final String FEEDER_NAME      = "feeder";
    public static final String LAUNCHER_NAME    = "launcher";
    public static final String INTAKE_NAME      = "intake";
    public static final String IMU_NAME         = "imu";
    public static final String PUSHER_NAME      = "Wall-E";


    // ---------------- DRIVE CONSTANTS (TODO: set to your robot) ----------------
    public static final double DRIVE_TICKS_PER_MOTOR_REV = 28.0;     // REV HD Hex bare motor
    public static final double DRIVE_GEAR_RATIO = 3.61 * 5.23;       // TODO actual UltraPlanetary ratio (4:1 x 5:1 shown)
    public static final double WHEEL_DIAMETER_IN = 3.54;             // TODO 90 mm wheel shown; measure yours
    public static final double TICKS_PER_INCH =
            (DRIVE_TICKS_PER_MOTOR_REV * DRIVE_GEAR_RATIO) / (Math.PI * WHEEL_DIAMETER_IN);
    public static final double DRIVE_CALIBRATION = 1.0;              // TODO Phase 3: commanded / actual distance


    // ---------------- MECHANISM CONSTANTS (TODO: tune in Phase 3) ----------------
    public static final double LAUNCHER_TARGET_VELOCITY = 1800;      // ticks per second
    public static final double LAUNCHER_TOLERANCE = 60;              // ticks per second
    public static final double READY_HOLD_SEC = 0.10;                // launcher must stay in range this long
    public static final double FEEDER_POWER = 1.0;
    public static final double FEED_TIME_SEC = 0.35;                 // time to push ONE pollen
    public static final double INTAKE_POWER = 1.0;
    public static final double PUSHER_RETRACTED = 0.0;               // TODO tune: servo position when pulled back
    public static final double PUSHER_EXTENDED  = 0.5;               // TODO tune: servo position when pushing


    // ---------------- IMU MOUNTING (TODO: match how the hub sits on the robot) ----------------
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;


    // ---------------- HARDWARE ----------------
    // Public so older OpModes keep working. New code should prefer the getters below.
    public DcMotorEx rightDrive, leftDrive, launcher, intake;
    public CRServo feeder;
    public Servo pusher;   // null if PUSHER_NAME is not in the Driver Hub configuration
    public IMU imu;


    private double launcherTarget = 0;


    // Debounce state for launcherReady()
    private static final double READY_STALE_SEC = 0.10;  // gap in polling that invalidates the hold timer
    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime sinceLastReadyCheck = new ElapsedTime();


    // By default Wall-E is disabled: no mapping, no movement at INIT,
    // and the existing push/retract helpers are no-ops.
    public void init(HardwareMap hw) {
        init(hw, false);
    }

    // Only explicitly opted-in legacy OpModes may use the pusher.
    public void init(HardwareMap hw, boolean enablePusherControl) {
        // Bulk reads: one hub read per loop instead of one per encoder/velocity call.
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }


        // The configured motor names are physically opposite: the motor named
        // rightDrive is mounted on the robot's left side, and vice versa.
        // Map the fields by physical side so positive arcade-drive power means
        // forward toward the intake (the front of the robot).
        rightDrive = hw.get(DcMotorEx.class, RIGHT_DRIVE_NAME);
        leftDrive = hw.get(DcMotorEx.class, LEFT_DRIVE_NAME);
        feeder     = hw.get(CRServo.class, FEEDER_NAME);
        launcher   = hw.get(DcMotorEx.class, LAUNCHER_NAME);
        intake     = hw.get(DcMotorEx.class, INTAKE_NAME);
        // Never send an automatic position command at INIT. In the disabled
        // mode Wall-E is not mapped, so pushPollen/retractPusher do nothing.
        pusher     = enablePusherControl ? hw.tryGet(Servo.class, PUSHER_NAME) : null;


        // TODO Phase 1: flip any motor that spins the wrong way.
        // With the intake as the front, both physical drive sides must move
        // toward the intake when commanded with positive forward power.
        rightDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        feeder.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);


        // Drive: brake so the robot stops crisply; encoders reset to 0.
        for (DcMotorEx m : new DcMotorEx[]{rightDrive, leftDrive}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // encoders still count
        }


        // Launcher: velocity control so every shot leaves at the same speed.
        // FLOAT so it coasts down when switched off (see stopLauncher()).
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // Control Hub IMU.
        imu = hw.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(HUB_LOGO_DIRECTION, HUB_USB_DIRECTION)));
        imu.resetYaw();
    }


    // ---------------- DRIVE ----------------


    /** Arcade drive: forward = +1 drives forward, turn = +1 turns right (clockwise). */
    public void arcadeDrive(double forward, double turn) {
        double left = forward + turn;
        double right = forward - turn;
        double max = Math.max(1.0, Math.max(Math.abs(left), Math.abs(right)));
        rightDrive.setPower(left / max);
        leftDrive.setPower(right / max);
    }


    public void stopDrive() {
        rightDrive.setPower(0);
        leftDrive.setPower(0);
    }


    public int getLeftTicks()  { return rightDrive.getCurrentPosition(); }
    public int getRightTicks() { return leftDrive.getCurrentPosition(); }


    /** Zeroes both drive encoders and leaves them counting (RUN_WITHOUT_ENCODER). */
    public void resetDriveEncoders() {
        for (DcMotorEx m : new DcMotorEx[]{rightDrive, leftDrive}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }


    /** Heading in degrees. Counter-clockwise (left turn) is positive. */
    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }


    public void resetHeading() {
        imu.resetYaw();
    }


    // ---------------- LAUNCHER ----------------


    /** Closed-loop launcher speed in encoder ticks per second. */
    public void setLauncherVelocity(double ticksPerSec) {
        if (ticksPerSec != launcherTarget) readyTimer.reset(); // new target: must settle again
        launcherTarget = ticksPerSec;
        launcher.setVelocity(ticksPerSec);
    }


    /** Turns the launcher off and lets it coast (zero power + FLOAT). */
    public void stopLauncher() {
        launcherTarget = 0;
        launcher.setPower(0);
    }


    /** Raw open-loop power, for the test OpMode only. Clears the velocity target. */
    public void setLauncherPower(double power) {
        launcherTarget = 0;
        launcher.setPower(power);
    }


    public double getLauncherTarget() {
        return launcherTarget;
    }


    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }


    /**
     * True only when the launcher is spinning, within tolerance of its target, and has STAYED
     * there for READY_HOLD_SEC. Call it every loop. If it hasn't been called for a moment (for
     * example during a sleep), the hold timer restarts so stale readings can't count.
     */
    public boolean launcherReady() {
        if (sinceLastReadyCheck.seconds() > READY_STALE_SEC) readyTimer.reset();
        sinceLastReadyCheck.reset();


        boolean inBand = launcherTarget > 0
                && Math.abs(launcher.getVelocity() - launcherTarget) < LAUNCHER_TOLERANCE;
        if (!inBand) readyTimer.reset();
        return inBand && readyTimer.seconds() >= READY_HOLD_SEC;
    }


    // ---------------- FEEDER / INTAKE ----------------


    public void setFeeder(double power) { feeder.setPower(power); }


    public void setIntake(double power) { intake.setPower(power); }


    // ---------------- POLLEN PUSHER ----------------


    public boolean hasPusher() { return pusher != null; }


    public void pushPollen()    { if (pusher != null) pusher.setPosition(PUSHER_EXTENDED); }


    public void retractPusher() { if (pusher != null) pusher.setPosition(PUSHER_RETRACTED); }


    public void stopAll() {
        stopDrive();
        stopLauncher();
        setFeeder(0);
        setIntake(0);
    }
}