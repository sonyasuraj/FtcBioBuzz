package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;


/**
 * Phase 1 test: run each motor by itself and watch its encoder.
 * Also used in Phase 3 to measure ticks per inch (push the robot by hand and read the counts).
 * gamepad1:
 *   left stick Y  -> leftDrive      right stick Y -> rightDrive
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *   A (hold)      -> intake         B (hold)      -> feeder
 *   Y (hold)      -> launcher at 50% power
 *   X             -> reset drive encoders and IMU heading
 *   d-pad up      -> press once: pollen pusher (Wall-E) out; press again: back
 */
//@TeleOp(name = "Robot Test", group = "Test")
public class RobotTest extends OpMode {


    private final RobotHardware robot = new RobotHardware();


    // Wall-E toggle state
    private boolean pusherOut = false;    // true when Wall-E is pushed out
    private boolean lastDpadUp = false;   // was d-pad up pressed last loop?


    @Override
    public void init() {
        robot.init(hardwareMap);
        telemetry.addLine("Ready. Lift the drive wheels off the ground for the first run.");
    }


    @Override
    public void loop() {
        robot.leftDrive.setPower(-gamepad1.left_stick_y * 0.5);
        robot.rightDrive.setPower(-gamepad1.right_stick_y * 0.5);
        robot.setIntake(gamepad1.a ? 0.5 : 0);
        double targetRpm = gamepad1.y ? 1200.0:0.0;
        double ticksPerFlyWheelRev = 28.0;

        robot.setFeeder(gamepad1.b ? 0.5 : 0);
        robot.launcher.setVelocity(targetRpm);
        //robot.launcher.setsetPower(gamepad1.y ? 0.9 : 0);


        // Pollen pusher (Wall-E): each press of d-pad up switches between out and back.
        if (gamepad1.dpad_up && !lastDpadUp) {   // button was JUST pressed (not held)
            pusherOut = !pusherOut;              // flip: out -> back, back -> out
            if (pusherOut) {
                robot.pushPollen();
            } else {
                robot.retractPusher();
            }
        }
        lastDpadUp = gamepad1.dpad_up;           // remember for next loop


        if (gamepad1.x) {
            for (DcMotorEx m : new DcMotorEx[]{robot.leftDrive, robot.rightDrive}) {
                m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            robot.imu.resetYaw();
        }


        int l = robot.leftDrive.getCurrentPosition();
        int r = robot.rightDrive.getCurrentPosition();
        telemetry.addData("leftDrive ticks", l);
        telemetry.addData("rightDrive ticks", r);
        telemetry.addData("Measured ticks/inch (if pushed 48 in)", "%.1f", (l + r) / 2.0 / 48.0);
        telemetry.addData("Code ticks/inch", "%.1f", RobotHardware.TICKS_PER_INCH);
        telemetry.addData("Feeder", "CR Servo (no encoder ticks)");
        telemetry.addData("Pollen pusher", robot.hasPusher()
                ? String.format("position %.2f", robot.pusher.getPosition())
                : "NOT FOUND - add a Servo named '" + RobotHardware.PUSHER_NAME
                + "' in the Driver Hub config");
        telemetry.addData("launcher velocity (ticks/s)", "%.0f", robot.launcher.getVelocity());
        telemetry.addData("Heading (deg)", "%.1f", robot.getHeading());
        telemetry.update();
    }
}

