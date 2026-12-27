package org.firstinspires.ftc.teamcode;

import android.util.Size;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import java.util.*;

//@Autonomous(name="BIOBUZZ Autonomous V42 - Wall Offset", group="BIOBUZZ")
public class AutonomousModeSensorv42 extends LinearOpMode {
    // DRIVE SETTINGS
    static final double DRIVE_POWER = 0.45;
    static final double MIN_DRIVE_POWER = 0.12;
    static final double HEADING_KP = 0.02;
    static final double SLOWDOWN_IN = 4.0;

    static final double TARGET_RPM = 2700.0;
    static final double MIN_RPM = 2600.0;
    static final double SPINUP_RPM = 2650.0;
    static final double TICKS_PER_REV = 28.0;
    static final int TARGET_COUNT = 3;
    static final double TIMEOUT_SEC = 8.5;
    static final double FIRST_EXIT_SEC = 0.20; // flywheel only; feeder stops at third passage
    static final double FIRST_INTAKE_PULSE_SEC = 0.40;
    static final double FIRST_INTAKE_REST_SEC = 0.50;
    static final double FIRST_CLEAR_SEC = 0.50;
    static final double DEFAULT_THRESHOLD_CM = 5.0;
    static final double HYSTERESIS_CM = 0.3;

    static final double FEEDER_LEAD_SEC = 0.20;
    static final double INTAKE_PULSE_SEC = 0.30;
    static final double INTAKE_REST_SEC = 0.60;
    static final double CLEAR_SEC = 0.60;
    static final double FINAL_CLEAR_SEC = 0.75;
    static final double LAUNCH_DEBOUNCE_SEC = 0.025;

    private static final int TARGET=3;
    private static final double BLOCKED_RESUME_SEC=.35;
    private static final double PRE_TURN_WALL_MOVE_IN=4.0; // positive = intake forward
    private static final double PRE_TURN_WALL_POWER=.25;
    private static final double PRE_TURN_WALL_TIMEOUT=2.0;
    private static final double HOME_TOLERANCE_IN=2.0;
    // Set either sign to -1 if that encoder decreases during forward driving.
    private static final double LEFT_ENCODER_SIGN=1, RIGHT_ENCODER_SIGN=1;
    private static final double TRANSIT_DRIVE_POWER=.65;
    private static final double MATCH_LIMIT=29.0;
    private ElapsedTime matchTimer;
    private boolean timeLeft(){return opModeIsActive() && matchTimer.seconds()<MATCH_LIMIT && !gamepad1.b && !gamepad2.b;}
    private static final double SEARCH_POWER=.40, SEARCH_MAX_SEC=4.0, SEARCH_MAX_DEG=110, INITIAL_TURN_DEG=95;
    private static final double SEARCH_SIGN=1.0; // positive is right, verify on robot
    private static final double ROW_MAX_HEADING_ERROR=18, ROW_APPROACH_POWER=.28;
    private static final double CENTER=320, ENTRY_Y=365, HALF_WIDTH=140;
    private static final double TIMEOUT=27, TURN_SIGN=1.0;
    private static double slew(double current,double goal,double step){return current+clip(goal-current,step);}
    private static final double BLIND_Y=280, BLIND_CREEP=.80, BLIND_SETTLE=.45;
    private static boolean nearAligned(Ball b){return aligned(b) && b.r.y+b.r.height>=BLIND_Y;}
    private final RobotHardware robot=new RobotHardware();
    private VisionPortal portal;
    private static double clip(double v,double max){return Math.max(-max,Math.min(max,v));}
    private static boolean entry(Ball b){return Math.abs(b.x-CENTER)<=HALF_WIDTH && b.r.y+b.r.height>=ENTRY_Y && b.area>=700;}
    private static Ball find(Frame f,Ball last){
        for(Ball b:f.balls) if(last!=null && b.id==last.id) return b;
        return null;
    }
    private static boolean aligned(Ball b){return Math.abs(b.x-CENTER)<=HALF_WIDTH-25;}
    private static Ball preferred(Frame f){
        // The exposed end is normally the closest ball in the ground-facing image.
        // Prefer its bottom edge over the center of a touching row.
        Ball best=null; double score=-Double.MAX_VALUE;
        for(Ball b:f.balls){double v=b.r.y+b.r.height-.12*Math.abs(b.x-CENTER);
            if(v>score){score=v;best=b;}}
        return best;
    }
    // Distance thresholds are adjustable in INIT. Infinity means out of range.
    private static final double DEBOUNCE=.045;
    private static boolean isNear(double cm,double threshold){
        return Double.isFinite(cm) && cm>0 && cm<=threshold;
    }
    private static boolean isClear(double cm,double threshold){
        return cm==Double.POSITIVE_INFINITY || (Double.isFinite(cm) && cm>=threshold+HYSTERESIS_CM);
    }
    private static class Passage {
        boolean armed=false, occupied=false;
        double nearSince=-1, clearSince=-1;
        boolean update(double cm,double threshold,double now){
            boolean near=isNear(cm,threshold);
            boolean clear=isClear(cm,threshold);
            nearSince=near?(nearSince<0?now:nearSince):-1;
            clearSince=clear?(clearSince<0?now:clearSince):-1;
            if(clearSince>=0 && now-clearSince>=DEBOUNCE){
                boolean passed=armed && occupied;
                occupied=false;armed=true;return passed;
            }
            if(armed && nearSince>=0 && now-nearSince>=DEBOUNCE)occupied=true;
            return false;
        }
    }
    @Override public void runOpMode(){
        Vision vision=new Vision();
        RevColorSensorV3 sensor=hardwareMap.get(RevColorSensorV3.class,"pollenSensor");
        double threshold=DEFAULT_THRESHOLD_CM;
        double emptyCm=Double.NaN, ballCm=Double.NaN;
        boolean lastX=false,lastY=false;
        boolean up=false,down=false;
        Passage passage=new Passage();
        int count=0,left=0,right=0,lastFrame=-1;
        Ball target=null;
        double forward=0,turn=0,intake=0,motionAt=0,cameraWait=-1,lostAt=-1,occupiedAt=-1,pauseUntil=0,targetAt=0,invalidAt=-1;
        boolean driving=false;
        double appliedForward=0,appliedTurn=0,previousTime=0;
        boolean initialTurnDone=false;
        double gardenHeading=0, rightHeadingSign=1;
        final double gardenLimitIn=59.25-18.0; // provisional clearance from hive-center reference
        double gardenTravelIn=0;
        int scanLeft=0, scanRight=0;
        double initialHeading=0, initialTurnAt=-1;
        double lastFrontAt=-1;
        boolean finishPickup=false;
        String state="INIT",result="Safety timeout";
        robot.init(hardwareMap);
        try {
            robot.stopAll();
            portal=new VisionPortal.Builder().setCamera(hardwareMap.get(WebcamName.class,"Webcam 1"))
                .setCameraResolution(new Size(640,480)).addProcessor(vision).build();
            while(opModeInInit()){
                if(gamepad1.dpad_up && !up)threshold=Math.min(15,threshold+.5);
                if(gamepad1.dpad_down && !down)threshold=Math.max(1,threshold-.5);
                up=gamepad1.dpad_up;down=gamepad1.dpad_down;
                double cm=sensor.getDistance(DistanceUnit.CM);
                // Capture stationary samples with motors OFF. X=empty, Y=pollen.
                if(gamepad1.x && !lastX) emptyCm=cm;
                if(gamepad1.y && !lastY) ballCm=cm;
                if((gamepad1.x && !lastX)||(gamepad1.y && !lastY)) {
                    if(Double.isFinite(ballCm) && ballCm>0 &&
                       (emptyCm==Double.POSITIVE_INFINITY || (Double.isFinite(emptyCm) && emptyCm-ballCm>=1.0))) {
                        double candidate=emptyCm==Double.POSITIVE_INFINITY?ballCm+0.5:(emptyCm+ballCm-HYSTERESIS_CM)/2.0;
                        if(candidate>=1 && candidate<=15) threshold=candidate;
                    }
                }
                lastX=gamepad1.x;lastY=gamepad1.y;
                telemetry.addData("Calibration empty / pollen cm","%.2f / %.2f",emptyCm,ballCm);
                telemetry.addData("RGB","%d / %d / %d",sensor.red(),sensor.green(),sensor.blue());
                telemetry.addData("Sensor state",isNear(cm,threshold)?"POLLEN":isClear(cm,threshold)?"CLEAR":"UNCERTAIN");
                telemetry.addLine("X: capture empty path | Y: capture pollen | D-pad: fine tune");
                telemetry.addData("Camera",portal.getCameraState());
                telemetry.addLine("INIT ONLY: press START to enable motors");
                telemetry.addData("Visible",vision.frame.balls.size());
                telemetry.addData("Distance / threshold cm","%.2f / %.1f",cm,threshold);
                telemetry.addLine("Load four preloads; first launch targets three; D-pad adjusts threshold");telemetry.update();sleep(50);
            }
            waitForStart();
            if(!opModeIsActive())return;
            matchTimer=new ElapsedTime();
            boolean firstLaunchConfirmed=launchPreloads(sensor,threshold);
            if(!firstLaunchConfirmed){
                robot.stopAll();
                telemetry.addLine("First launch unconfirmed - continuing route if time permits");telemetry.update();
            }
            if(!timeLeft())return;
            robot.stopAll();
            telemetry.addLine(firstLaunchConfirmed?"Launch complete - starting garden collection":"Launch unconfirmed - starting garden collection");telemetry.update();
            HomePose home=new HomePose(); // original launch position, BEFORE wall move
            if(!moveCloserBeforeTurn(home)){
                robot.stopDrive();
                telemetry.addLine("Wall approach incomplete - continuing original turn if time permits");
                telemetry.update();
                if(!timeLeft())return;
            }
            ElapsedTime timer=new ElapsedTime();
            while(timeLeft() && timer.seconds()<TIMEOUT && count<TARGET){
                home.update();
                double now=timer.seconds();Frame f=vision.frame;
                double cm=sensor.getDistance(DistanceUnit.CM),age=(System.nanoTime()-f.updated)/1e6;
                if(gamepad1.b || gamepad2.b){result="Manual abort";break;}
                boolean valid=cm==Double.POSITIVE_INFINITY || (Double.isFinite(cm) && cm>0);
                if(!valid){if(invalidAt<0)invalidAt=now;}else invalidAt=-1;
                // Poll independently of camera frame rate. No vision path increments count.
                // A retained preload is occupancy evidence, not a new collection.
                if(!passage.armed && isNear(cm,threshold)){passage.armed=true;passage.occupied=true;}
                if(passage.update(cm,threshold,now) && initialTurnDone){
                    count++;lastFrontAt=-1;finishPickup=false;target=null;lostAt=-1;pauseUntil=now+.08;driving=false;lastFrame=-1;
                    robot.stopAll();forward=turn=intake=appliedForward=appliedTurn=0;
                    if(count>=TARGET){result="Three sensor passages detected";break;}
                }
                if(passage.occupied){if(occupiedAt<0)occupiedAt=now;}else occupiedAt=-1;
                boolean storedPollen = initialTurnDone && occupiedAt>=0 && now-occupiedAt>=BLOCKED_RESUME_SEC;
                // A stored ball may remain under the sensor with the feeder OFF.
                // Continue vision-guided collection without inventing additional counts.
                boolean fresh=portal.getCameraState()==VisionPortal.CameraState.STREAMING && f.number>0 && age<=500;
                if(!fresh){if(cameraWait<0)cameraWait=now;}else if(cameraWait>=0){cameraWait=-1;finishPickup=false;target=null;lostAt=-1;lastFrame=-1;}
                if(initialTurnDone && cameraWait>=0 && now-cameraWait>(f.number==0?5:2)){result="Camera unavailable";break;}
                if(initialTurnDone && invalidAt>=0 && now-invalidAt>1){result="Invalid sensor readings";break;}
                if(!fresh || !valid || !passage.armed || now<pauseUntil){
                    forward=turn=intake=0;driving=false;lastFrame=-1;
                    if(!fresh || !valid || !passage.armed){lastFrontAt=-1;finishPickup=false;target=null;lostAt=-1;}
                    state=!fresh?"CAMERA WAIT":!valid?"SENSOR INVALID":!passage.armed?"WAIT FOR CLEAR SENSOR":"PICKUP CONFIRMED";
                    if(initialTurnDone && !passage.armed && now>2){result="Sensor not clear at start: empty robot or adjust threshold";break;}
                }else if(passage.occupied && !storedPollen){
                    lastFrontAt=-1;finishPickup=false;lostAt=-1;target=null;
                    forward=turn=0;intake=0;state="BALL AT SENSOR";lastFrame=-1;
                }else {
                    // Finish a previously aligned pickup even if it leaves the camera view.
                    // Evaluate the deadline every control loop, not just on new frames.
                    Ball candidate=preferred(f);
                    Ball b=find(f,target);
                    if(candidate!=null && nearAligned(candidate)) lastFrontAt=now;
                    if(!finishPickup && candidate==null && ((target!=null && nearAligned(target) && b==null) || (lastFrontAt>=0 && now-lastFrontAt<.35))){
                        finishPickup=true;lostAt=now;lastFrontAt=-1;
                    }
                    if(finishPickup){
                        double elapsed=now-lostAt;
                        turn=0;
                        if(elapsed<BLIND_CREEP){forward=.22;intake=RobotHardware.INTAKE_POWER;state="BLIND PICKUP - STRAIGHT";}
                        else if(elapsed<BLIND_CREEP+BLIND_SETTLE){forward=0;intake=RobotHardware.INTAKE_POWER;state="BLIND PICKUP - SETTLE";}
                        else{finishPickup=false;target=null;lostAt=-1;forward=turn=intake=0;state="PICKUP UNCONFIRMED - HOLD";lastFrame=-1;}
                    }else if(f.number!=lastFrame){
                        lastFrame=f.number;forward=turn=intake=0;
                        if(candidate!=null && (b==null || (candidate.r.y+candidate.r.height>b.r.y+b.r.height+20))){b=candidate;target=b;targetAt=now;}
                        if(b==null){target=null;state="NO TARGET - HOLD";}
                        else{
                            target=b;double error=b.x-CENTER;
                            forward=aligned(b)?(b.y>=310?.25:.38):ROW_APPROACH_POWER;
                            turn=Math.abs(error)<=55?0:TURN_SIGN*clip((error-Math.copySign(55,error))*.0018,.22);
                            intake=RobotHardware.INTAKE_POWER;state=aligned(b)?"STRAIGHT - FRONT POLLEN":"STEER - SIDE POLLEN";
                            if(initialTurnDone && now-targetAt>5){result="Target stalled - advancing to second hive";break;}
                        }
                    }
                }
                // Initial post-hive turn: complete heading change before pursuing pollen.
                if(!initialTurnDone){
                    if(initialTurnAt<0){initialTurnAt=now;initialHeading=robot.getHeading();}
                    double delta=robot.getHeading()-initialHeading;
                    if(!Double.isFinite(delta)){result="Initial turn timeout";break;}
                    while(delta>180)delta-=360;
                    while(delta< -180)delta+=360;
                    double remaining=INITIAL_TURN_DEG-Math.abs(delta);
                    telemetry.addData("Initial turn degrees", "%.1f / %.1f",Math.abs(delta),INITIAL_TURN_DEG);
                    if(remaining<=0){
                        initialTurnDone=true;rightHeadingSign=Math.signum(delta);gardenHeading=robot.getHeading();scanLeft=robot.getLeftTicks();scanRight=robot.getRightTicks();target=null;lastFrame=-1;lastFrontAt=-1;finishPickup=false;lostAt=-1;
                        forward=turn=intake=0;state="INITIAL TURN COMPLETE";
                    }else if(now-initialTurnAt>=SEARCH_MAX_SEC){result="Initial turn timeout";break;}
                    else{
                        forward=intake=0;turn=SEARCH_SIGN*Math.max(.18,Math.min(SEARCH_POWER,remaining*.018));
                        target=null;lastFrame=-1;lastFrontAt=-1;finishPickup=false;lostAt=-1;
                        state="INITIAL SWIFT RIGHT TURN";
                    }
                }
                // Continuous straight search; count all wheel travel after the initial turn.
                if(initialTurnDone){
                    int gl=robot.getLeftTicks(), gr=robot.getRightTicks();
                    gardenTravelIn+=(Math.abs(gl-scanLeft)+Math.abs(gr-scanRight))/2.0
                            /(RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION);
                    scanLeft=gl;scanRight=gr;
                    if(gardenTravelIn>=gardenLimitIn){result="Garden distance limit reached";break;}
                    if(fresh && valid && passage.armed && (!passage.occupied || storedPollen) && now>=pauseUntil
                            && !finishPickup && f.balls.isEmpty()
                            && (state.equals("NO TARGET - HOLD") || state.equals("FORWARD GARDEN SCAN"))){
                        forward=.30;turn=0;intake=0;
                        state="FORWARD GARDEN SCAN";lastFrame=-1;
                    }
                }
                // Limit steering away from the wall-parallel entry heading.
                // No wall-distance sensor is installed: this is a heading guard,
                // not a guarantee of physical wall clearance.
                if(initialTurnDone){
                    double rowError=wrapHeading(robot.getHeading()-gardenHeading);
                    if(!Double.isFinite(rowError)){result="Invalid garden heading";break;}
                    if(Math.abs(rowError)>=ROW_MAX_HEADING_ERROR){
                        forward=0;
                        turn=SEARCH_SIGN*rightHeadingSign*clip(-rowError*.018,.30);
                        intake=0;state="ROW HEADING RECOVERY";lastFrame=-1;
                    }else if(forward>0){
                        // Keep the scoop on the wall-parallel row during forward collection.
                        // Vision still selects pollen and controls intake and forward speed.
                        turn=Math.abs(rowError)<=1.5?0:
                                SEARCH_SIGN*rightHeadingSign*clip(-rowError*.025,.18);
                    }else if(turn*SEARCH_SIGN*rightHeadingSign*rowError>0){
                        turn*=Math.max(0,1-Math.abs(rowError)/ROW_MAX_HEADING_ERROR);
                    }
                    telemetry.addData("Row heading error","%.1f",rowError);
                }
                telemetry.addData("Stored pollen at sensor",storedPollen?"OCCUPIED - CONTINUE SCAN":"NO");
                home.report();
                telemetry.addData("Garden travel / limit inches","%.1f / %.1f",gardenTravelIn,gardenLimitIn);
                telemetry.addData("Camera frame",f.number);
                robot.setFeeder(0);robot.setLauncherVelocity(0);robot.setIntake(intake);
                double dt=Math.max(.005,Math.min(.05,now-previousTime));previousTime=now;
                // Ramp motion only while pursuing a target; safety stops remain immediate.
                if(forward==0 && turn==0){appliedForward=appliedTurn=0;robot.stopDrive();}
                else{
                    appliedForward=slew(appliedForward,forward,2.0*dt);
                    appliedTurn=slew(appliedTurn,turn,2.5*dt);
                    robot.arcadeDrive(appliedForward,appliedTurn);
                }
                int l=robot.getLeftTicks(),r=robot.getRightTicks();
                if(Math.abs(appliedForward)+Math.abs(appliedTurn)<.12){driving=false;motionAt=now;left=l;right=r;}
                else if(!driving || Math.abs(l-left)+Math.abs(r-right)>=8){driving=true;motionAt=now;left=l;right=r;}
                else if(now-motionAt>1.2){result="Drive stalled: check wheels, motor mode and wiring";break;}
                telemetry.addData("Sensor passages","%d / %d",count,TARGET);
                telemetry.addData("Match seconds remaining", "%.1f", MATCH_LIMIT-matchTimer.seconds());
                telemetry.addData("State",state);telemetry.addData("Motor commands","drive %.2f / turn %.2f / intake %.2f",forward,turn,intake);telemetry.addData("Distance / threshold cm","%.2f / %.1f",cm,threshold);
                telemetry.addData("Sensor",passage.occupied?"BALL PRESENT":passage.armed?"CLEAR / ARMED":"WAIT CLEAR");
                telemetry.addData("Visible",f.balls.size());
                telemetry.addData("Blind pickup",finishPickup?String.format(java.util.Locale.US,"%.2f s",now-lostAt):"OFF");
                telemetry.addData("Target ID / X",target==null?"None":String.format(java.util.Locale.US,"%d / %.0f",target.id,target.x));telemetry.addData("Frame age ms","%.0f",age);
                telemetry.addData("Applied drive / turn","%.2f / %.2f",appliedForward,appliedTurn);telemetry.addData("Encoders","%d / %d",l,r);
                telemetry.addData("Time","%.1f",now);telemetry.update();sleep(10);
            }
            robot.stopAll();
            home.update();
            boolean normalCollectionEnd=!result.startsWith("Drive stalled") && !result.equals("Manual abort") && !result.equals("Initial turn timeout");
            boolean pollenEvidence=count>0 || passage.occupied || isNear(sensor.getDistance(DistanceUnit.CM),threshold);
            telemetry.addData("Collection exit",result);
            telemetry.addData("Pollen evidence",pollenEvidence);
            if(timeLeft() && initialTurnDone && normalCollectionEnd){
                telemetry.addLine("Returning to original launch position");telemetry.update();
                result=returnToHome(sensor,threshold,home,rightHeadingSign);
            }else{
                telemetry.addData("Return home skipped",!timeLeft()?"Time expired or abort":!initialTurnDone?"Initial turn incomplete":result);
            }
            if(matchTimer.seconds()>=MATCH_LIMIT)result="Match time limit reached";telemetry.addData("Result",result);telemetry.addData("Last state",state);telemetry.addData("Initial turn completed",initialTurnDone);telemetry.addData("Sensor passages","%d / %d",count,TARGET);telemetry.update();
            while(opModeIsActive())sleep(100);
        }finally{robot.stopAll();if(portal!=null)portal.close();vision.release();}
    }
    private boolean launchPreloads(RevColorSensorV3 sensor,double threshold){
        return launchPreloads(sensor,threshold,true);
    }
    private boolean launchPreloads(RevColorSensorV3 sensor,double threshold,boolean positionFirst){
        int count=0, entries=0;
        long samples=0;
        double minDistance=Double.POSITIVE_INFINITY,maxDistance=Double.NEGATIVE_INFINITY,sampleRate=0,rpm=0;
        String result="Launch incomplete";
        try {
            if(positionFirst) robot.resetHeading();
            telemetry.addLine(positionFirst?"Driving backward 7 inches":"Second hive: stationary launch");
            telemetry.update();
            robot.setFeeder(0);
            robot.setIntake(0);
            // Spin up during positioning; feeding remains disabled until stopped.
            robot.setLauncherVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
            ElapsedTime positioningTimer = new ElapsedTime();
            if(positionFirst) driveInches(-7.0, DRIVE_POWER, robot.getHeading(), 2.0);
            robot.stopDrive();
            if (!timeLeft() || gamepad1.b || gamepad2.b) return false;
            final double positioningSeconds = positioningTimer.seconds();
            // Reassert velocity after drive stop in case hardware stop affects launcher.
            robot.setLauncherVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
            ElapsedTime timer = new ElapsedTime();
            ElapsedTime display = new ElapsedTime();
            boolean armed = false, present = false, feeding = false, intakeOn = false;
            double feederSince = 0, pulseSince = 0, nextPulse = 0, finalSince = -1;
            boolean finalClearing = false;
            ElapsedTime rpmTimer = new ElapsedTime();
            // Start the feeder immediately after positioning if the launcher is ready.
            // Sample the preloaded sensor BEFORE enabling the feeder.
            double preloadCm = sensor.getDistance(DistanceUnit.CM);
            present = isNear(preloadCm,threshold);
            armed = present || isClear(preloadCm,threshold);
            if (present) entries++;
            rpm = robot.getLauncherVelocity() * 60.0 / TICKS_PER_REV;
            final double rpmAtStop = rpm;
            double firstFeedAt = -1;
            boolean spunUp = rpm >= MIN_RPM;
            if (spunUp && timeLeft() && !gamepad1.b && !gamepad2.b) {
                robot.setFeeder(RobotHardware.FEEDER_POWER);
                feeding = true;
                feederSince = timer.seconds();
                firstFeedAt = feederSince;
            }
            boolean firstRpm = true;
            double nearSince = -1, clearSince = -1;
            double activeFeedSeconds = 0, lastLoop = 0, clearFeedSince = -1;
            final double exitSec = positionFirst ? FIRST_EXIT_SEC : FINAL_CLEAR_SEC;
            final double pulseSec = positionFirst ? FIRST_INTAKE_PULSE_SEC : INTAKE_PULSE_SEC;
            final double restSec = positionFirst ? FIRST_INTAKE_REST_SEC : INTAKE_REST_SEC;
            int rpmDips = 0;
            boolean rpmDipArmed = false;
            while (timeLeft() && (finalClearing
                    ? timer.seconds() < finalSince + exitSec
                    : timer.seconds() < (positionFirst ? TIMEOUT_SEC : 7.0))) {
                if (gamepad1.b || gamepad2.b) { result = "Manual abort"; break; }
                double cm = sensor.getDistance(DistanceUnit.CM);
                boolean valid = Double.isFinite(cm) && cm > 0;
                samples++;
                if (valid) {
                    minDistance = Math.min(minDistance, cm);
                    maxDistance = Math.max(maxDistance, cm);
                }
                sampleRate = samples / Math.max(0.001, timer.seconds());
                boolean clear = isClear(cm,threshold);
                double now = timer.seconds();
                boolean near = isNear(cm,threshold);
                nearSince = near ? (nearSince < 0 ? now : nearSince) : -1;
                clearSince = clear ? (clearSince < 0 ? now : clearSince) : -1;
                if (!finalClearing && clearSince >= 0 && now - clearSince >= LAUNCH_DEBOUNCE_SEC) {
                    if (armed && present && firstFeedAt >= 0) {
                        if (count < TARGET_COUNT) count++;
                        nextPulse = now + (positionFirst ? FIRST_CLEAR_SEC : CLEAR_SEC);
                    }
                    present = false;
                    armed = true;
                } else if (!finalClearing && nearSince >= 0 && now - nearSince >= LAUNCH_DEBOUNCE_SEC) {
                    armed = true;
                    if (!present) entries++;
                    present = true;
                }
                if (clear && feeding && !present) {
                    if (clearFeedSince < 0) clearFeedSince = now;
                } else clearFeedSince = -1;
                if (count >= TARGET_COUNT && !finalClearing) {
                    robot.setIntake(0);
                    intakeOn = false;
                    if (positionFirst) {
                        robot.setFeeder(0);
                        feeding = false;
                    }
                    finalClearing = true;
                    finalSince = now;
                }
                if (finalClearing && now - finalSince >= exitSec) {
                    result = "Three passages detected";
                    break;
                }
                if (firstRpm || rpmTimer.milliseconds() >= 50) {
                    rpm = robot.getLauncherVelocity() * 60.0 / TICKS_PER_REV;
                    rpmTimer.reset();
                    firstRpm = false;
                }
                // Initial spin-up, then allow normal speed dips between shots.
                if (rpm >= MIN_RPM) spunUp = true;
                // RPM dips are diagnostic only: never double-count sensor passages.
                if (rpm >= MIN_RPM) rpmDipArmed = true;
                if (rpmDipArmed && rpm < 2350 && firstFeedAt >= 0) {
                    rpmDips++; rpmDipArmed = false;
                }
                boolean enable = spunUp && rpm >= MIN_RPM && !(positionFirst && finalClearing);
                // Strict three-passage target: do not infer completion from an empty sensor.
                if (feeding) activeFeedSeconds += Math.max(0, now - lastLoop);
                lastLoop = now;
                if (enable != feeding) {
                    robot.setFeeder(enable ? RobotHardware.FEEDER_POWER : 0);
                    feeding = enable;
                    if (enable) { feederSince = now; if (firstFeedAt < 0) firstFeedAt = now; }
                }
                // Overhead sensor may see a stationary preload or intake paddle.
                // Pulse intake independently of sensor occupancy, only while feeder is enabled.
                boolean canIntake = enable && !finalClearing && now >= nextPulse
                        && now - feederSince >= FEEDER_LEAD_SEC;
                if (intakeOn && (!canIntake || now - pulseSince >= pulseSec)) {
                    robot.setIntake(0);
                    intakeOn = false;
                    nextPulse = Math.max(nextPulse, now + restSec);
                } else if (!intakeOn && canIntake) {
                    robot.setIntake(RobotHardware.INTAKE_POWER);
                    intakeOn = true;
                    pulseSince = now;
                }
                // Limit display updates, not sensor polling.
                if (display.milliseconds() >= 250) {
                    telemetry.addData("Pollen count", "%d / %d", count, TARGET_COUNT);
                    telemetry.addData("Positioning seconds", "%.2f", positioningSeconds);
                    telemetry.addData("RPM at drive stop", "%.0f", rpmAtStop);
                    telemetry.addData("First feed delay", "%.2f s", firstFeedAt < 0 ? now : firstFeedAt);
                    telemetry.addData("Active feeder seconds", "%.1f", activeFeedSeconds);
                    telemetry.addData("Clear feeding seconds", "%.2f", clearFeedSince<0?0:now-clearFeedSince);
                    telemetry.addData("RPM dips (diagnostic)", rpmDips);
                    telemetry.addData("RPM", "%.0f / %.0f", rpm, TARGET_RPM);
                    telemetry.addData("Distance cm", "%.2f", cm);
                    telemetry.addData("Threshold cm", "%.1f", threshold);
                    telemetry.addData("Sensor", present ? "BALL DETECTED" : armed ? "CLEAR / WAITING" : "CLEAR PATH TO ARM");
                    telemetry.addData("Feeding", feeding ? "ON" : !spunUp ? "WAITING FOR SPIN-UP" : "LOW RPM - RECOVERING");
                    telemetry.addData("Intake", intakeOn ? "PULSE ON" : "OFF / WAITING");
                    telemetry.addData("Final clearing", finalClearing);
                    if (finalClearing) telemetry.addData("Clear seconds remaining", "%.1f", Math.max(0, exitSec - (now - finalSince)));
                    telemetry.addData("Detection entries", entries);
                    telemetry.addData("Reads/sec", "%.1f", sampleRate);
                    telemetry.addData("Min / max finite cm", "%.2f / %.2f", minDistance, maxDistance);
                    telemetry.addData("Elapsed seconds", "%.1f", timer.seconds());
                    telemetry.addLine("B: abort | STOP: end test");
                    telemetry.update();
                    display.reset();
                }
            }
            if (finalClearing && timer.seconds() >= finalSince + exitSec
                    && timeLeft() && !result.equals("Manual abort")) {
                result = "Three passages detected";
            } else if (!finalClearing && timer.seconds() >= (positionFirst ? TIMEOUT_SEC : 7.0)
                    && !result.equals("Manual abort")) {
                result = "Safety timeout";
            }
            boolean success=timeLeft() && !result.equals("Manual abort") && finalClearing && timer.seconds()>=finalSince+exitSec && count>=TARGET_COUNT;
            telemetry.addData("Launch result",success?"Three passages; exit clearing completed":result);
            telemetry.addData("Launch passages",count);
            telemetry.addData("Match seconds remaining", "%.1f", MATCH_LIMIT-matchTimer.seconds());
            telemetry.addData("Transition", success ? "READY FOR TURN" : count<TARGET_COUNT ? "COUNT UNVERIFIED" : "BLOCKED: clearing incomplete or match ended");telemetry.update();
            return success;
        } finally {robot.stopAll();robot.retractPusher();}
    }
    private static double wrapHeading(double angle){
        if(!Double.isFinite(angle))return Double.NaN;
        while(angle>180)angle-=360;
        while(angle< -180)angle+=360;
        return angle;
    }
    private boolean turnTo(double heading,double rightHeadingSign){
        ElapsedTime clock=new ElapsedTime();
        try {
            while(timeLeft() && clock.seconds()<4.0){
                double error=wrapHeading(heading-robot.getHeading());
                if(!Double.isFinite(error))return false;
                if(Math.abs(error)<=2.0)return true;
                robot.arcadeDrive(0,SEARCH_SIGN*rightHeadingSign*Math.copySign(Math.max(.18,Math.min(SEARCH_POWER,Math.abs(error)*.018)),error));
                telemetry.addData("Transit heading error",error);telemetry.update();sleep(10);
            }
            return false;
        } finally {robot.stopDrive();}
    }
    // Local coordinate frame: +X is the robot's original forward direction.
    // IMU angles are used directly, so either yaw convention works.
    private final class HomePose {
        final double heading=robot.getHeading();
        double x=0,y=0,lastHeading=heading;
        int left=robot.getLeftTicks(),right=robot.getRightTicks();
        boolean valid=Double.isFinite(heading);
        void update(){
            int l=robot.getLeftTicks(),r=robot.getRightTicks();
            double h=robot.getHeading();
            if(!Double.isFinite(h)){valid=false;return;}
            double d=(LEFT_ENCODER_SIGN*(l-left)+RIGHT_ENCODER_SIGN*(r-right))/
                (2.0*RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION);
            double mid=Math.toRadians(wrapHeading(lastHeading-heading)+wrapHeading(h-lastHeading)/2.0);
            x+=d*Math.cos(mid);y+=d*Math.sin(mid);
            left=l;right=r;lastHeading=h;
        }
        double distance(){return Math.hypot(x,y);}
        double bearing(){return wrapHeading(heading+Math.toDegrees(Math.atan2(-y,-x)));}
        void report(){
            telemetry.addData("Home X / Y inches","%.1f / %.1f",x,y);
            telemetry.addData("Return distance inches","%.1f",distance());
            telemetry.addData("Home heading","%.1f",heading);
        }
    }
    // Move along the original launch heading before the 95-degree turn.
    // Do not reset encoders: HomePose must track this extra displacement.
    private boolean moveCloserBeforeTurn(HomePose pose){
        ElapsedTime clock=new ElapsedTime();
        double direction=Math.signum(PRE_TURN_WALL_MOVE_IN);
        double target=Math.abs(PRE_TURN_WALL_MOVE_IN);
        double startX=pose.x;
        try {
            while(timeLeft() && clock.seconds()<PRE_TURN_WALL_TIMEOUT){
                pose.update();
                if(!pose.valid)return false;
                double traveled=direction*(pose.x-startX);
                double error=wrapHeading(pose.heading-robot.getHeading());
                if(!Double.isFinite(error) || Math.abs(error)>10 || traveled<-.35)return false;
                telemetry.addData("State","PRE-TURN WALL APPROACH");
                telemetry.addData("Wall approach inches","%.2f / %.2f",traveled,target);
                pose.report();telemetry.update();
                if(traveled>=target)return true;
                double power=Math.max(.12,Math.min(PRE_TURN_WALL_POWER,(target-traveled)*.12));
                robot.arcadeDrive(direction*power,clip(-error*HEADING_KP,.15));
                sleep(10);
            }
            return false;
        }finally{robot.stopDrive();pose.update();}
    }
    private String returnToHome(RevColorSensorV3 sensor,double threshold,HomePose pose,double sign){
        robot.stopAll();
        pose.update();
        if(!pose.valid)return "Return home: invalid odometry";
        ElapsedTime clock=new ElapsedTime();
        double progressAt=0, best=pose.distance();
        try {
            while(timeLeft() && clock.seconds()<10.0){
                pose.update();
                if(!pose.valid)return "Return home: invalid IMU";
                double distance=pose.distance();
                if(distance<=HOME_TOLERANCE_IN)break;
                double error=wrapHeading(pose.bearing()-robot.getHeading());
                if(!Double.isFinite(error))return "Return home: invalid heading";
                // Reverse if it requires less turning; rear launcher remains off.
                double direction=1;
                if(Math.abs(error)>90){direction=-1;error=wrapHeading(error+180);}
                double steer=SEARCH_SIGN*sign*clip(error*.018,.40);
                double power=Math.abs(error)>15?0:direction*Math.max(.16,Math.min(TRANSIT_DRIVE_POWER,distance*.055));
                robot.arcadeDrive(power,steer);
                if(distance<best-.5){best=distance;progressAt=clock.seconds();}
                if(clock.seconds()-progressAt>3.5)return "Return home: no position progress";
                pose.report();telemetry.addData("Return heading error","%.1f",error);
                telemetry.addData("State","RETURN HOME");telemetry.update();sleep(10);
            }
        }finally{robot.stopDrive();}
        pose.update();
        if(!timeLeft() || !pose.valid || pose.distance()>HOME_TOLERANCE_IN)return "Return home incomplete";
        if(!turnTo(pose.heading,sign))return "Home launcher alignment incomplete";
        pose.update();pose.report();telemetry.update();
        if(!pose.valid || pose.distance()>HOME_TOLERANCE_IN)return "Home position shifted during alignment";
        return launchPreloads(sensor,threshold,false)?"Home launch passages complete":"Home launch unconfirmed";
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

        while (timeLeft()
                && timer.seconds() < timeoutSec && !gamepad1.b && !gamepad2.b) {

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
            if(!Double.isFinite(error))break;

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

    private static class Ball {
        final Rect r;final double x,y,area;final int id;
        Ball(Rect r,double area,int id) {this.r=r;this.area=area;this.id=id;x=r.x+r.width/2.0;y=r.y+r.height/2.0;}
    }
    private static class Track {
        Ball ball;int missed;
        Track(Ball b){ball=b;}
    }
    private static class Frame {
        final List<Ball> balls;final long updated;final int number;final boolean entryYellow;
        Frame(List<Ball> b,long u,int n,boolean yellow){entryYellow=yellow;balls=Collections.unmodifiableList(b);updated=u;number=n;}
    }
    private static class Vision implements VisionProcessor {
        volatile Frame frame=new Frame(Collections.emptyList(),0,0,false);
        private final Mat hsv=new Mat(),mask=new Mat(),hierarchy=new Mat();
        private final Mat kernel=Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE,new org.opencv.core.Size(3,3));
        private final List<Track> tracks=new ArrayList<>();
        private int seq,nextId=1;
        @Override public void init(int w,int h,CameraCalibration c){}
        @Override public synchronized Object processFrame(Mat input,long captureTimeNanos) {
            Imgproc.cvtColor(input,hsv,Imgproc.COLOR_RGB2HSV);
            Core.inRange(hsv,new Scalar(18,65,75),new Scalar(55,255,255),mask);
            Imgproc.medianBlur(mask,mask,3); // Avoid closing gaps between neighboring pollen.
            List<MatOfPoint> contours=new ArrayList<>();List<Ball> detections=new ArrayList<>();
            Imgproc.findContours(mask,contours,hierarchy,Imgproc.RETR_EXTERNAL,Imgproc.CHAIN_APPROX_SIMPLE);
            boolean entryYellow=false;
            for(MatOfPoint c:contours) {
                double a=Imgproc.contourArea(c);Rect r=Imgproc.boundingRect(c);double ratio=r.width/(double)Math.max(1,r.height);
                boolean near=r.y+r.height>=ENTRY_Y && Math.abs(r.x+r.width/2.0-CENTER)<=HALF_WIDTH;
                if(near && a>=350)entryYellow=true;
                if(a>=180 && a<=100000 && !splitContour(c,r,detections) && ((ratio>=.55 && ratio<=1.8 && a/(r.width*(double)r.height)>.40) || (near && a>=700 && ratio>=.25 && ratio<=5 && a/(r.width*(double)r.height)>.20))) detections.add(new Ball(r,a,-1));
                c.release();
            }
            // Greedy global one-to-one matching with position and area gates.
            List<Ball> visible=new ArrayList<>();boolean[] used=new boolean[detections.size()];
            Set<Track> matched=new HashSet<>();
            while(true) {
                Track bestTrack=null;int bestIndex=-1;double best=Double.POSITIVE_INFINITY;
                for(Track t:tracks) if(!matched.contains(t)) {
                    for(int i=0;i<detections.size();i++) if(!used[i]) {
                        Ball d=detections.get(i),p=t.ball;
                        double distance=Math.hypot(d.x-p.x,d.y-p.y),ratio=d.area/p.area;
                        if(distance>100+10*t.missed || ratio<.25 || ratio>4.0) continue;
                        double cost=distance+25*Math.abs(Math.log(ratio));
                        if(cost<best){best=cost;bestTrack=t;bestIndex=i;}
                    }
                }
                if(bestTrack==null) break;
                Ball d=detections.get(bestIndex);Ball b=new Ball(d.r,d.area,bestTrack.ball.id);
                bestTrack.ball=b;bestTrack.missed=0;matched.add(bestTrack);used[bestIndex]=true;visible.add(b);
            }
            Iterator<Track> it=tracks.iterator();
            while(it.hasNext()){Track t=it.next();if(!matched.contains(t) && ++t.missed>10)it.remove();}
            for(int i=0;i<detections.size();i++) if(!used[i]) {
                Ball d=detections.get(i);Ball b=new Ball(d.r,d.area,nextId++);tracks.add(new Track(b));visible.add(b);
            }
            Frame f=new Frame(visible,System.nanoTime(),++seq,entryYellow);frame=f;return f;
        }
        // Filled silhouette removes pollen holes. Extract distance maxima with
        // iterative suppression, then partition pixels by nearest normalized seed.
        private boolean splitContour(MatOfPoint contour, Rect r, List<Ball> out) {
            if(r.width<20 || r.height<20)return false;
            Mat shape=Mat.zeros(r.height+4,r.width+4,CvType.CV_8UC1);
            Mat dist=new Mat(), work=new Mat(), hierarchyLocal=new Mat();
            try {
                Imgproc.drawContours(shape,Collections.singletonList(contour),0,new Scalar(255),-1,
                    Imgproc.LINE_8,hierarchyLocal,0,new Point(2-r.x,2-r.y));
                Imgproc.distanceTransform(shape,dist,Imgproc.DIST_L2,5);
                dist.copyTo(work);
                double max=Core.minMaxLoc(dist).maxVal;
                if(max<5)return false;
                List<Point> centers=new ArrayList<>();List<Double> radii=new ArrayList<>();
                for(int j=0;j<8;j++){
                    Core.MinMaxLocResult peak=Core.minMaxLoc(work);
                    if(peak.maxVal<Math.max(5,max*.52))break;
                    Point pt=peak.maxLoc;double radius=peak.maxVal;
                    boolean distinct=true;
                    for(int k=0;k<centers.size();k++){
                        Point q=centers.get(k);
                        if(Math.hypot(pt.x-q.x,pt.y-q.y)<.80*(radius+radii.get(k)))distinct=false;
                    }
                    if(distinct){centers.add(pt);radii.add(radius);}
                    Imgproc.circle(work,pt,(int)Math.ceil(radius*1.45),new Scalar(0),-1);
                }
                int n=centers.size();if(n<2)return false;
                int w=shape.cols(),h=shape.rows();byte[] fg=new byte[w*h];shape.get(0,0,fg);
                int[] x0=new int[n],y0=new int[n],x1=new int[n],y1=new int[n],area=new int[n];
                Arrays.fill(x0,w);Arrays.fill(y0,h);
                for(int y=0;y<h;y++)for(int x=0;x<w;x++){
                    if(fg[y*w+x]==0)continue;
                    int best=0;double cost=Double.POSITIVE_INFINITY;
                    for(int k=0;k<n;k++){
                        Point q=centers.get(k);double d=Math.hypot(x-q.x,y-q.y)/radii.get(k);
                        if(d<cost){cost=d;best=k;}
                    }
                    x0[best]=Math.min(x0[best],x);y0[best]=Math.min(y0[best],y);
                    x1[best]=Math.max(x1[best],x);y1[best]=Math.max(y1[best],y);area[best]++;
                }
                List<Ball> parts=new ArrayList<>();
                for(int k=0;k<n;k++){
                    if(area[k]<180)continue;
                    int bw=x1[k]-x0[k]+1,bh=y1[k]-y0[k]+1;
                    double ratio=bw/(double)bh;
                    if(ratio<.40 || ratio>2.5 || area[k]/(double)(bw*bh)<.30)continue;
                    parts.add(new Ball(new Rect(r.x+x0[k]-2,r.y+y0[k]-2,bw,bh),area[k],-1));
                }
                if(parts.size()<2)return false;
                out.addAll(parts);return true;
            }finally{shape.release();dist.release();work.release();hierarchyLocal.release();}
        }
        @Override public void onDrawFrame(Canvas canvas,int w,int h,float scale,float density,Object context) {
            if(!(context instanceof Frame))return;
            Frame f=(Frame)context;Paint p=new Paint();p.setColor(Color.GREEN);p.setStrokeWidth(2*density);p.setStyle(Paint.Style.STROKE);
            for(Ball b:f.balls) {
                canvas.drawRect(b.r.x*scale,b.r.y*scale,(b.r.x+b.r.width)*scale,(b.r.y+b.r.height)*scale,p);
                p.setStyle(Paint.Style.FILL);p.setTextSize(14*density);canvas.drawText("ID "+b.id,b.r.x*scale,Math.max(14*density,b.r.y*scale),p);p.setStyle(Paint.Style.STROKE);
            }
            p.setColor(Color.RED);canvas.drawRect((float)(CENTER-HALF_WIDTH)*scale,(float)ENTRY_Y*scale,(float)(CENTER+HALF_WIDTH)*scale,480*scale,p);
        }
        synchronized void release(){hsv.release();mask.release();hierarchy.release();kernel.release();}
    }
}
