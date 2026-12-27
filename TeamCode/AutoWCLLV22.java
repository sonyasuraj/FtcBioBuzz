package org.firstinspires.ftc.teamcode;

import android.util.Size;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.Range;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Color;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import java.util.*;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

//@Autonomous(name="Auto WC LL V22 - RED", group="BIOBUZZ")
public class AutoWCLLV22 extends LinearOpMode {
    // Inches. Internal heading is intake direction, CCW from +X (V1).
    // Driver-facing heading is launcher clockwise from +Y.
    static final double WALL=70.67, WIDTH=18, LENGTH=18, START_X=12.67;
    static final double CENTER_BUFFER=1, ROW=56.5, TURN_X=15.5, LANE_X=43;
    // Provisional central keep-out from diagram, verify against field.
    static final double HIVE_X=25, HIVE_Y=21;
    // Provisional tuning values in inches, seconds and degrees.
    static final double TOP_SPEED=40, DECEL=55, LATENCY=.08;
    static final double TURN_RATE=220, TURN_DECEL=650;
    boolean top=false, park=false;
    double selectedStartAbsX=START_X;
    boolean lastStartLeft=false,lastStartRight=false;
    double side, wallSide, launchX, launchY, launchH, startH, startYaw;
    boolean launchPoseSaved=false;
    double lastLaunchActiveFeedSeconds=0;
    // V17: scoring remains identical to V16 R5. Parking is strictly additive.
    static final double POST_LAUNCH_PARK_DEADLINE=28.5;
    static final double MIN_POST_LAUNCH_PARK_TIME=.35;
    // Parking has no need for the tight shooting-position tolerance.
    static final double POST_LAUNCH_PARK_TOL=2.25;
    String secondLaunchOutcome="NOT ATTEMPTED", postLaunchParkOutcome="NOT ATTEMPTED";
    boolean postLaunchParkingActive=false;
    double secondLaunchEndSec=Double.NaN, postLaunchParkEndSec=Double.NaN;
    double savedReturnError=Double.NaN, savedReturnHeadingError=Double.NaN;
    static final class Zone {
        final double minX,maxX,minY,maxY;
        Zone(double a,double b,double c,double d){minX=a;maxX=b;minY=c;maxY=d;}
        double centerY(){return (minY+maxY)/2;}
    }
    static final Zone RED_ZONE=new Zone(-WALL,-59.67,23.56,46.56);
    static final Zone BLUE_ZONE=new Zone(59.67,WALL,-46.56,-23.56);
    static double extent(double angle){
        double a=Math.toRadians(angle);
        return (WIDTH*Math.abs(Math.sin(a))+LENGTH*Math.abs(Math.cos(a)))/2;
    }
    static boolean fits(double side,double x,double y,double h){
        double e=extent(h);
        return side*x-e>=CENTER_BUFFER-1e-6 && Math.abs(x)+e<=WALL+1e-6
            && Math.abs(y)+e<=WALL+1e-6
            && (Math.abs(x)>HIVE_X+e || Math.abs(y)>HIVE_Y+e);
    }
    static double speedLimit(double distance,double decel){
        double loss=LATENCY*decel;
        return Math.sqrt(loss*loss+2*decel*Math.max(0,distance))-loss;
    }
    double velocity,omega;
    long lastSample;
    double sampleDistance,sampleAngle;
    void sample(double distance,double degrees){
        sampleDistance+=distance;sampleAngle+=degrees;
        long now=System.nanoTime();
        double dt=(now-lastSample)*1e-9;
        if(dt>=.012){
            velocity=sampleDistance/dt;omega=sampleAngle/dt;
            lastSample=now;sampleDistance=sampleAngle=0;
        }
    }
    boolean halt(String reason){
        robot.stopDrive(); failure=reason;valid=false;return false;
    }
    // Check the moving footprint along the estimated braking arc.
    boolean clear(double v,double w){
        double d=v*(LATENCY+Math.abs(v)/(2*DECEL));
        double a=w*(LATENCY+Math.abs(w)/(2*TURN_DECEL));
        int n=(int)Math.ceil(Math.max(1,Math.max(Math.abs(d)*4,Math.abs(a))));
        if(n>1000)return false;
        double px=x,py=y;
        for(int i=1;i<=n;i++){
            double rad=Math.toRadians(h+a*(i-.5)/n);
            px+=d*Math.cos(rad)/n;py+=d*Math.sin(rad)/n;
            if(!fits(side,px,py,h+a*i/n))return false;
        }
        return true;
    }
    boolean drive(double p,double steer){
        if(!Double.isFinite(p)||!Double.isFinite(steer)||!active() || !fits(side,x,y,h))return halt("Outside pose limits or inactive");
        if(!clear(velocity,omega)){robot.stopDrive();mapWarning="Braking at boundary";return false;}
        for(double k=1;k>.09;k*=.8){
            if(clear(p*k*TOP_SPEED,steer*k*TURN_RATE/TURN_COMMAND_SIGN)){
                // Only the V17 parking phase has an earlier hard motor cutoff.
                // Recheck here, after computing the braking arc.
                if(postLaunchParkingActive && match.seconds()>=POST_LAUNCH_PARK_DEADLINE){
                    robot.stopDrive();return false;
                }
                robot.arcadeDrive(p*k,steer*k);return true;
            }
        }
        robot.stopDrive();mapWarning="Blocked by field map";return false;
    }
    static final double YAW_SIGN=1, TURN_COMMAND_SIGN=-1, LEFT_SIGN=1, RIGHT_SIGN=1;
    static final double HYSTERESIS_CM=.3, CENTER=320, HALF_WIDTH=140, ENTRY_Y=365;
    static final double TARGET_RPM = 2700.0;
    static final double MIN_RPM = 2600.0;
    static final double SPINUP_RPM = 2650.0;
    static final double TICKS_PER_REV = 28.0;
    static final int TARGET_COUNT = 3;
    static final double TIMEOUT_SEC = 4.5;
    static final double RETURN_RESERVE_RED = 14.0, RETURN_RESERVE_BLUE = 18.0;
    static final double FIRST_EXIT_SEC = 0.20; // flywheel only; feeder stops at third passage
    static final double FIRST_INTAKE_PULSE_SEC = 0.40;
    static final double FIRST_INTAKE_REST_SEC = 0.50;
    static final double FIRST_CLEAR_SEC = 0.50;
    static final double DEFAULT_THRESHOLD_CM = 5.0;

    static final double FEEDER_LEAD_SEC = 0.20;
    static final double INTAKE_PULSE_SEC = 0.30;
    static final double INTAKE_REST_SEC = 0.60;
    static final double CLEAR_SEC = 0.60;
    static final double FINAL_CLEAR_SEC = 0.75;
    static final double LAUNCH_DEBOUNCE_SEC = 0.025;

    final RobotHardware robot=new RobotHardware();
    
    RevColorSensorV3 sensor; ElapsedTime match;
    VisionPortal portal; Vision vision;
    // Limelight is independent of the Logitech garden camera.
    Limelight3A limelight;
    String llInitError="";
    static final double LL_CAMERA_HEIGHT_IN=9.5, LL_TAG_HEIGHT_IN=50.0;
    static final double LL_PITCH_UP_DEG=31.0;
    static final double LL_AIM_TOL_DEG=1.0, LL_AIM_OFFSET_DEG=0.0;
    static final double LL_TURN_SIGN=1.0; // verified in the standalone V16 aim test
    static final double LL_FIRST_AIM_SEC=2.0, LL_SECOND_AIM_SEC=1.45;
    static final double LL_SECOND_AIM_DEADLINE=25.5; // leave at least 3.5 s to feed
    static final double[] LL_CLUSTER_OFFSETS={-6.5,-2.75,2.75,6.5};
    // Full autonomous: automatic alliance/side tag selection only.
    // No manually selected test tag can block the launch.
    static final String LL_BUILD="FULL AUTONOMOUS V22 - COMMITTED ANGLED SCOOPS + PARK";
    String llDetectionStatus="NOT STARTED";
    double llLastTx=Double.NaN, llLastTy=Double.NaN, llLastDistance=Double.NaN;
    String llLastTags="NONE", llVisibleTags="NONE";
    String llLaunchMode="NOT STARTED", llFirstMode="NOT STARTED", llSecondMode="NOT STARTED";
    String llFirstDetail="NOT STARTED", llSecondDetail="NOT STARTED";
    static final double LL_NO_TAG_WAIT_SEC=.60, LL_LOST_TAG_WAIT_SEC=.18;
    static final double LL_RESTORE_RESERVE_SEC=.55, LL_STABLE_SEC=.12;
    // Photo-verified IDs 30-45; all four strips ascend left-to-right
    // when viewed from their own shooting side.
    static final double LL_MAX_FRAME_AGE_MS=150, LL_UPPER_MARGIN_DEG=5.0;
    long llFrameAgeMs=-1;
    int llLastGroup=-1;
    static final double CAMERA_YAW_SIGN=-1, CAMERA_HFOV=60, CAMERA_MAX_ANGLE=12;
    double x,y,h,lastYaw,threshold=6.0; int l,r,count; boolean valid=true;
    String state="INIT", failure="", mapWarning=""; int alliance=0;
    //@Autonomous(name="Auto WC LL V22 - BLUE", group="BIOBUZZ")
    public static class Blue extends AutoWCLLV22 {
        @Override protected int selectedAlliance(){return 1;}
    }
    protected int selectedAlliance(){return 0;}
    static double wrap(double a){return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(a)),Math.cos(Math.toRadians(a))));}
    static double clip(double a,double b){return Math.max(-b,Math.min(b,a));}
    double collectionDeadline(){return 29-(park?7:(side==wallSide?RETURN_RESERVE_RED:RETURN_RESERVE_BLUE));}
    boolean active(){return opModeIsActive() && match.seconds()<29 && valid;}
    void initPose(){
        side=alliance==0?-1:1;wallSide=top?1:-1;
        x=side*selectedStartAbsX;y=wallSide*(WALL-LENGTH/2);h=wallSide*90;startH=h;
        lastYaw=robot.getHeading();startYaw=lastYaw;l=robot.getLeftTicks();r=robot.getRightTicks();
        lastSample=System.nanoTime();valid=Double.isFinite(lastYaw);
    }
    void updatePose(){double yaw=robot.getHeading();int nl=robot.getLeftTicks(),nr=robot.getRightTicks();
        double scale=RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION;
        if(!Double.isFinite(yaw)||!Double.isFinite(scale)||scale<=0){valid=false;return;}
        double dh=YAW_SIGN*wrap(yaw-lastYaw), d=(LEFT_SIGN*(nl-l)+RIGHT_SIGN*(nr-r))/(2*scale);
        sample(d,dh);double mid=Math.toRadians(h+dh/2);x+=d*Math.cos(mid);y+=d*Math.sin(mid);h=wrap(h+dh);lastYaw=yaw;l=nl;r=nr;
    }
    void report(double tx,double ty){telemetry.addData("State",state);telemetry.addData("Pose X Y heading","%.2f %.2f %.1f",x,y,wrap(-90-h));telemetry.addData("Target","%.2f %.2f",tx,ty);telemetry.addData("Audience wall center distance",y+WALL);telemetry.addData("Pollen passages",count+" / 3");telemetry.addData("Collection deadline (match sec)",collectionDeadline());telemetry.addData("Time left","%.1f",29-match.seconds());telemetry.addData("Failure",failure);telemetry.addData("Map warning",mapWarning);reportNavigation();telemetry.update();}
    boolean fail(String why){failure=why;return false;}
    boolean turn(double target){
        ElapsedTime timer=new ElapsedTime();
        // Garden steering can correct a small residual heading error.
        // Preserve the original precision for shooting and other turns.
        double tolerance = ("GARDEN TRANSIT".equals(state) || state.startsWith("RETURN - TRANSIT")) ? 4.0 : 1.5;
        try{
            while(active()&&timer.seconds()<3){
                updatePose();
                double e=wrap(target-h);
                telemetry.addData("Turn target / error", "%.1f / %.1f", target, e);
                if(Math.abs(e)<=tolerance && Math.abs(omega)<12)return true;
                double limit=Math.min(.90,speedLimit(Math.abs(e),TURN_DECEL)/TURN_RATE);
                double p=Math.copySign(Math.max(.12,limit),e);
                if(Math.abs(e)<=tolerance || (omega*e>0 && Math.abs(omega)>limit*TURN_RATE+5))
                    robot.stopDrive();
                else drive(0,TURN_COMMAND_SIGN*p);
                report(x,y);sleep(12);
            }
            return halt("Turn blocked or timed out");
        }finally{robot.stopDrive();updatePose();}
    }
    boolean leg(double tx,double ty,boolean reverse){
        return leg(tx,ty,reverse,false);
    }
    // The fixed-line mode is used ONLY for outbound garden transit.
    // Never chase the instantaneous bearing to a nearly reached waypoint:
    // keep the precomputed travel heading and make small IMU corrections.
    boolean leg(double tx,double ty,boolean reverse,boolean fixedGardenLine){
        updatePose();
        double dist=Math.hypot(tx-x,ty-y);
        boolean garden = "GARDEN TRANSIT".equals(state);
        double arrival = garden ? 1.25 : (state.startsWith("RETURN - TRANSIT") ? 1.0 : .55);
        if(dist<=arrival)return active();
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        double target=wrap(bearing+(reverse?180:0));
        // Validate the segment before commanding a turn or translation.
        int steps=(int)Math.ceil(dist*4);
        for(int i=0;i<=steps;i++){
            double t=(double)i/steps;
            if(!fits(side,x+(tx-x)*t,y+(ty-y)*t,target))return halt("Invalid route segment");
        }
        if(Math.abs(wrap(target-h))>2&&!turn(target))return false;
        double ux=Math.cos(Math.toRadians(bearing)),uy=Math.sin(Math.toRadians(bearing));
        ElapsedTime timer=new ElapsedTime(),progress=new ElapsedTime();
        double best=dist;
        try{
            while(active()&&timer.seconds()<7){
                updatePose();
                double dx=tx-x,dy=ty-y,remain=dx*ux+dy*uy,cross=dy*ux-dx*uy;
                double distance=Math.hypot(dx,dy);
                if(distance<=arrival || (fixedGardenLine && remain<=.75)){
                    robot.stopDrive();
                    if(Math.abs(velocity)<2)return true;
                    sleep(12);continue;
                }
                
                if(distance<best-.1){best=distance;progress.reset();}
                if(!garden && (progress.seconds()>1.0 || Math.abs(cross)>3))return halt("Waypoint stalled or off course");
                if(garden && progress.seconds()>1.0)mapWarning="Garden waypoint: correcting course";
                double e=wrap(target+clip(cross*5,12)*Math.signum(remain)-h);
                if(garden && fixedGardenLine){
                    // Cross-track correction is deliberately small; the IMU
                    // keeps the chassis parallel to the planned line.
                    e=wrap(target+clip(cross*3.0,4.0)-h);
                }else if(garden){
                    double direct=Math.toDegrees(Math.atan2(dy,dx));
                    e=wrap(direct+(reverse?180:0)-h);
                    remain=distance;
                }
                double limit=speedLimit(Math.abs(remain),DECEL);
                double p=Math.copySign(Math.max(.13,Math.min(1,limit/TOP_SPEED)),remain)*(reverse?-1:1);
                if(Math.abs(velocity)>limit+1 && velocity*p>0)robot.stopDrive();
                else if(garden && Math.abs(e)>35)drive(0,TURN_COMMAND_SIGN*clip(e*.025,.45));
                else drive(p,TURN_COMMAND_SIGN*clip(e*.025,
                        fixedGardenLine?.20:(garden?.35:.18)));
                report(tx,ty);sleep(12);
            }
            return halt("Waypoint timed out");
        }finally{robot.stopDrive();updatePose();}
    }
    // Initial straight reverse: avoid generic waypoint steering at the wall.
    boolean leaveStartWall(){
        final double startX=x, targetY=wallSide*55.67, startH=h;
        final int startL=l, startR=r;
        ElapsedTime timer=new ElapsedTime();
        try {
            while(active() && timer.seconds()<2.5){
                updatePose();
                double remaining=wallSide*(y-targetY);
                telemetry.addData("Start remaining inches",remaining);
                telemetry.addData("Start encoder delta", "%d / %d",l-startL,r-startR);
                if(Math.abs(x-startX)>1.0 || Math.abs(wrap(h-startH))>4)
                    return halt("Initial reverse off course");
                if(remaining<=.55){robot.stopDrive();return true;}
                double power=Math.min(.55,Math.max(.25,speedLimit(remaining,DECEL)/TOP_SPEED));
                if(!drive(-power,0)){
                    if(!active())return false;
                    report(startX,targetY);sleep(12);continue;
                }
                if(timer.seconds()> .8 && Math.abs(l-startL)+Math.abs(r-startR)<4)
                    return halt("Initial reverse: no encoder motion");
                report(startX,targetY);sleep(12);
            }
            return halt("Initial reverse timed out");
        }finally{robot.stopDrive();updatePose();}
    }
    boolean routeFits(double tx,double ty){
        updatePose();
        double distance=Math.hypot(tx-x,ty-y);
        if(distance<=.55)return true;
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        double target=wrap(bearing+(Math.abs(wrap(bearing-h))>90?180:0));
        double delta=wrap(target-h);
        int turns=Math.max(1,(int)Math.ceil(Math.abs(delta)));
        for(int i=0;i<=turns;i++)if(!fits(side,x,y,h+delta*i/turns))return false;
        int steps=Math.max(1,(int)Math.ceil(distance*4));
        for(int i=0;i<=steps;i++){
            double t=(double)i/steps;
            if(!fits(side,x+(tx-x)*t,y+(ty-y)*t,target))return false;
        }
        return true;
    }
    boolean go(double tx,double ty){
        updatePose();
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        return leg(tx,ty,Math.abs(wrap(bearing-h))>90);
    }
    // V15 coordinate-only approach: reach the perimeter turning lane first,
    // merge gently toward the wall, then travel parallel to it. The 18-inch
    // square needs approximately 12.73 inches of turning radius at 45 deg.
    // Do not request a 90-degree turn with only one inch of wall clearance.
    static final double GARDEN_TURNING_Y=56.5;
    static final double GARDEN_NEAR_WALL_Y=59.0;
    static final double GARDEN_APPROACH_X=33.0;
    static final double GARDEN_VISION_X=38.0;
    static final double GARDEN_VISION_BOTTOM=330.0;
    // Garden entry is a region, not a precision shooting pose.
    static final double GARDEN_ENTRY_X_TOL=4.0;
    static final double GARDEN_ENTRY_Y_TOL=4.0;
    static final double GARDEN_ENTRY_HEADING_TOL=22.0;
    String gardenExitReason="NOT STARTED";
    double gardenEntryEndSec=Double.NaN, gardenCollectionEndSec=Double.NaN;

    boolean gardenNearEntry(){
        return fits(side,x,y,h) && side*x>=GARDEN_APPROACH_X-GARDEN_ENTRY_X_TOL
                && side*y>=ROW-GARDEN_ENTRY_Y_TOL;
    }
    boolean gardenEntryReady(double rowHeading){
        // Facing broadly down the row is enough for the camera/IMU
        // collector to finish alignment. No exact waypoint is necessary.
        return gardenNearEntry() && Math.abs(wrap(h-rowHeading))<=GARDEN_ENTRY_HEADING_TOL
                && navTurnFits(x,y,h,rowHeading);
    }
    double gardenCollectionHardLimit(){
        // Only the collection window gets extra opportunity. The actual
        // estimated return-route reserve and original shooting deadlines
        // still apply, so this is not extra time taken from the launches.
        if(park)return collectionDeadline()+.50;
        return Math.min(RETURN_DRIVE_END-2.5,
                collectionDeadline()+(side==wallSide?3.85:3.50));
    }

    boolean gardenLineTo(double tx,double ty){
        updatePose();
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        telemetry.addData("Garden coordinate leg","%.2f, %.2f",tx,ty);
        return leg(tx,ty,Math.abs(wrap(bearing-h))>90,true);
    }

    boolean gardenForwardMergeFits(double tx,double ty,double rowHeading){
        updatePose();
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        // At the end of a near-wall merge, facing outward matters: a reverse
        // choice would leave the chassis needing an unsafe 180-degree turn.
        return returnSweepFits(x,y,h,bearing) && returnLineFits(tx,ty,bearing)
                && returnSweepFits(tx,ty,bearing,rowHeading);
    }

    boolean gardenTransitToRow(double rowHeading){
        robot.setIntake(0);
        gardenExitReason="APPROACHING GARDEN";
        double deadline=Math.min(RETURN_DRIVE_END-4,
                Math.min(gardenCollectionHardLimit()-.50,
                        collectionDeadline()+(side==wallSide?2.0:3.5)));
        double gy=side*(side==wallSide?GARDEN_NEAR_WALL_Y:ROW);
        boolean reached=navigateTo(side*GARDEN_APPROACH_X,gy,rowHeading,deadline,"GARDEN TRANSIT");
        updatePose();
        if(!reached && active() && !gardenEntryReady(rowHeading)
                && match.seconds()<deadline && Math.abs(gy-side*ROW)>.1
                && !gardenNearEntry()){
            reached=navigateTo(side*GARDEN_APPROACH_X,side*ROW,rowHeading,deadline,"GARDEN TRANSIT");
            updatePose();
        }
        // If the chassis is already in the garden, don't give up simply
        // because a precise final turn timed out. Finish a legal short turn
        // only if the measured footprint permits it.
        if(!gardenEntryReady(rowHeading) && active() && gardenNearEntry()
                && navTurnFits(x,y,h,rowHeading)){
            double alignEnd=Math.min(gardenCollectionHardLimit()-.20,
                    match.seconds()+.85);
            if(match.seconds()<alignEnd)navTurn(rowHeading,alignEnd);
            updatePose();
        }
        robot.stopDrive();
        gardenEntryEndSec=match.seconds();
        if(active() && gardenEntryReady(rowHeading)){
            gardenExitReason=reached?"ENTRY REACHED":"NEARBY ENTRY ACCEPTED";
            telemetry.addData("Garden approach",gardenExitReason);telemetry.update();
            return true;
        }
        gardenExitReason="ENTRY INCOMPLETE - "+navRoute;
        telemetry.addData("Garden approach",gardenExitReason);
        telemetry.addData("Garden entry pose","%.2f / %.2f / %.1f",x,y,h);
        telemetry.update();
        return false;
    }

    boolean parkRobot(){
        Zone z=alliance==0?RED_ZONE:BLUE_ZONE;
        // Same final safe coordinate as V16; no unnecessary trip to the
        // extreme wall followed by a second trip back inward to turn.
        return navigateTo(side*(WALL-extent(45)-1),z.centerY(),startH,28.5,"PARK - DYNAMIC")
                || fail("Parking coordinate not reached");
    }
    // V17 uses the identical mapped parking target from the measured pose.
    // Do not require a final orientation: parking does not need launcher aim.
    // The existing planner and braking controller still validate every leg.
    void parkAfterSecondLaunch(){
        // launchPreloads has exited and already stopped all scoring motors.
        robot.stopAll();
        secondLaunchEndSec=match.seconds();
        Zone z=alliance==0?RED_ZONE:BLUE_ZONE;
        double gx=side*(WALL-extent(45)-1),gy=z.centerY();
        try{
            if(!active()){
                postLaunchParkOutcome="SKIPPED - OPMODE INACTIVE";
                return;
            }
            if(POST_LAUNCH_PARK_DEADLINE-match.seconds()<MIN_POST_LAUNCH_PARK_TIME){
                postLaunchParkOutcome="SKIPPED - NO TIME LEFT";
                return;
            }
            updatePose();
            // Reuse R5's legal route planner. Only this final phase permits
            // any safe terminal heading, avoiding a needless turn in the zone.
            postLaunchParkingActive=true;
            boolean arrived=navigateTo(gx,gy,startH,POST_LAUNCH_PARK_DEADLINE,
                    "PARK AFTER SECOND LAUNCH",false);
            // If the drive deadline arrives just as the robot enters the
            // target tolerance, brake and verify its actual settled pose.
            // No driving is allowed during this last confirmation window.
            robot.stopAll();
            updatePose();
            if(!arrived && active())
                arrived=navSettle(Math.min(29,match.seconds()+.50));
            if(arrived && Math.hypot(gx-x,gy-y)<=POST_LAUNCH_PARK_TOL+.35 &&
                    fits(side,x,y,h) && Math.abs(velocity)<1.5 && Math.abs(omega)<7){
                postLaunchParkOutcome="TARGET REACHED (ODOMETRY)";
            }else if(!active() || match.seconds()>=POST_LAUNCH_PARK_DEADLINE){
                postLaunchParkOutcome="TIME/STOP LIMIT - TARGET UNCONFIRMED";
            }else{
                postLaunchParkOutcome="PATH/DRIVE NOT COMPLETED";
            }
        }finally{
            robot.stopAll();
            postLaunchParkingActive=false;
            postLaunchParkEndSec=match.seconds();
            state=secondLaunchOutcome+" | PARK: "+postLaunchParkOutcome;
            telemetry.addData("Second launch result",secondLaunchOutcome);
            telemetry.addData("Post-launch parking",postLaunchParkOutcome);
            telemetry.addData("Parking target X/Y","%.2f / %.2f",gx,gy);
            telemetry.addData("Parking distance remaining (in)","%.2f",Math.hypot(gx-x,gy-y));
            telemetry.addData("Second launch end / parking end (s)","%.2f / %.2f",secondLaunchEndSec,postLaunchParkEndSec);
            telemetry.update();
        }
    }

    // Collection-only geometry: preserve the proven transit/turning lane.
    // The requested point is 11 inches along the pollen-side perimeter
    // from the corner, with the robot center 10 inches inside that wall.
    // Red (-59.67,-60.67), Blue (+59.67,+60.67); 2 in end-wall gap,
    // 1 in side-wall gap with the 18-inch chassis facing along the row.
    static final double GARDEN_WALL_GAP=1.0;
    static final double GARDEN_CORNER_OFFSET=11.0;
    static final double GARDEN_SEARCH_END_X=WALL-GARDEN_CORNER_OFFSET;
    static final double GARDEN_SEARCH_Y=WALL-WIDTH/2-GARDEN_WALL_GAP;
    static final double GARDEN_ANGLE_MARGIN=.55;
    double gardenLimitHeading(double desired,double rowHeading){
        double space=Math.min(Math.min(WALL-Math.abs(x),WALL-Math.abs(y)),
                              side*x-CENTER_BUFFER)-GARDEN_ANGLE_MARGIN;
        // On our square chassis, projected half-width is 9*(cos(a)+sin(a)).
        double ratio=space/(Math.hypot(WIDTH,LENGTH)/2.0);
        double limit=ratio>=1?45:Math.toDegrees(Math.asin(Math.max(0,ratio)))-45;
        limit=Math.max(0,Math.min(32,limit*.75));
        return wrap(rowHeading+clip(wrap(desired-rowHeading),limit));
    }

    // V19: retain V17's proven approach authority; shave only the final
    // scoop power. V18 slowed too early and repeatedly retreated.
    // Camera pixels are proximity cues, not calibrated inch measurements.
    static final double PICKUP_ALIGNED_POWER=.35, PICKUP_OFFCENTER_POWER=.33;
    static final double PICKUP_SLOW_START_Y=300;
    static final double PICKUP_STALL_START_POWER=.40;
    static final double PICKUP_FIRST_STALL_SEC=.80;
    static final double PICKUP_FIRST_RETRY_SEC=.85;
    static double gardenPickupPower(Ball b,double cruise){
        if(b==null)return cruise;
        double bottom=b.r.y+b.r.height;
        double fraction=Math.max(0,Math.min(1,(bottom-PICKUP_SLOW_START_Y)/(ENTRY_Y-PICKUP_SLOW_START_Y)));
        fraction=fraction*fraction*(3-2*fraction);
        double pickup=Math.abs(b.x-CENTER)<HALF_WIDTH?PICKUP_ALIGNED_POWER:PICKUP_OFFCENTER_POWER;
        return Math.min(cruise,cruise+(pickup-cruise)*fraction);
    }

    // A conservative coordinate fallback if contours are missing or
    // merged near the corner. Keep enough forward torque to reach the
    // pollen; only a visible close target uses the softer 33-35% drive.
    static double gardenCornerPickupPower(double remaining,double cruise){
        double f=Math.max(0,Math.min(1,(14.0-remaining)/6.0));
        f=f*f*(3-2*f);
        return Math.min(cruise,.78+(.48-.78)*f);
    }

    // During a bounded stall retry, briefly restore V17's breakaway
    // torque only while nearly stationary. As soon as the chassis moves,
    // resume the normal visual approach power. No momentum into a scoop.
    static double gardenRetryPower(Ball b,double cruise,double speed,boolean infield){
        if(b==null)return cruise;
        double requested=infield?cruise:Math.max(PICKUP_STALL_START_POWER,cruise);
        double gentle=gardenPickupPower(b,requested);
        if(!infield && Math.abs(speed)<2.0)
            return Math.max(PICKUP_STALL_START_POWER,gentle);
        return gentle;
    }

    double gardenCameraAngle(Ball b){
        return CAMERA_YAW_SIGN*Math.toDegrees(Math.atan((b.x-CENTER)/
                (CENTER/Math.tan(Math.toRadians(CAMERA_HFOV/2)))));
    }

    // End collection in the original V6 transit lane. Back away from the
    // perimeter with a small, legal steering angle rather than turning
    // sideways at the wall. Leave the actual return path unchanged.
    void gardenLeaveWall(double rowY,double heading){
        if(!active())return;
        ElapsedTime timer=new ElapsedTime();
        double dir=Math.cos(Math.toRadians(heading));
        double wallSign=Math.signum(rowY);
        try{
            while(active() && timer.seconds()<2.4){
                updatePose();
                if(!active() || wallSign*y<=Math.abs(rowY)+.25)break;
                state="COLLECT - CLEAR WALL FOR RETURN";
                double offset=clip((rowY-y)*dir*(-1)*8.0,48);
                double desired=gardenLimitHeading(wrap(heading+offset),heading);
                double err=wrap(desired-h);
                // Reverse makes the small wallward heading move the chassis infield.
                drive(-.62,TURN_COMMAND_SIGN*clip(err*.036,.24));
                report(x,rowY);sleep(15);
            }
        }finally{robot.stopDrive();updatePose();}
    }
    // V11: rank individual *visible* pollen, not the entire cluster.
    // Image depth is only a proximity cue; it is not a calibrated inch range.
    // Reachability uses the existing coordinate/IMU footprint limit. A low
    // score is a preference, never a reason to stop the collection mission.
    double adaptivePollenScore(Ball ball,Frame frame,double rowHeading,
                               double inward,int lastId,boolean pickupInProgress,
                               int failedId,double avoidUntil,double now){
        double bottom=ball.r.y+ball.r.height;
        double bearing=gardenCameraAngle(ball);
        double worldAim=wrap(h+bearing);
        double rowOffset=wrap(worldAim-rowHeading);
        double reachable=gardenLimitHeading(worldAim,rowHeading);
        double clipped=Math.abs(wrap(worldAim-reachable));
        double nearest=Double.POSITIVE_INFINITY;
        for(Ball other:frame.balls){
            if(other.id==ball.id)continue;
            double diameter=Math.max(16,(ball.r.width+other.r.width)*.5);
            nearest=Math.min(nearest,Math.hypot(ball.x-other.x,ball.y-other.y)/diameter);
        }
        boolean isolated=nearest>1.45;
        boolean ahead=Math.abs(bearing)<=10;
        boolean infield=rowOffset*inward>6;
        boolean wallSide=rowOffset*inward< -6;
        double value=bottom-.32*Math.abs(ball.x-CENTER)
                -Math.min(55,clipped*2.1);
        if(ahead)value+=30;
        if(isolated)value+=18;
        if(infield && clipped<15)value+=38;
        if(wallSide && !isolated)value-=22;
        if(ball.id==lastId)value+=pickupInProgress?48:22;
        // Temporarily prefer another available ball if the last scoop failed.
        // If this is the only ball visible, it can still win the ranking.
        if(ball.id==failedId && now<avoidUntil)value-=65;
        return value;
    }

    // Extra recovery room is worth using only if the camera actually sees
    // an infield alternative and the current footprint restricts its bearing.
    boolean gardenNeedsInfieldRoom(Frame frame,boolean fresh,double rowHeading,
                                   double inward){
        if(!fresh || frame==null)return false;
        for(Ball ball:frame.balls){
            double aim=wrap(h+gardenCameraAngle(ball));
            if(wrap(aim-rowHeading)*inward>10 &&
                Math.abs(wrap(aim-gardenLimitHeading(aim,rowHeading)))>8)return true;
        }
        return false;
    }

    // A curve can be blocked at the perimeter even when driving straight
    // down the row is legal. Prefer usable straight motion over a tiny,
    // scaled steering command that cannot overcome the motors' deadband.
    boolean gardenAdvance(double power,double steer,double rowHeading){
        if(active() && power>0 && Math.abs(wrap(h-rowHeading))<=10.0
                && fits(side,x,y,h) && clear(velocity,omega)
                && !clear(power*.55*TOP_SPEED,steer*.55*TURN_RATE/TURN_COMMAND_SIGN)
                && clear(power*.55*TOP_SPEED,0)){
            mapWarning="Garden: straight advance instead of blocked steering";
            return drive(power,0);
        }
        return drive(power,steer);
    }

    // V22: angled, sequential scoops. Coordinates below are a staging
    // point and nominal row estimates from the approved corner, NOT
    // fixed commands or fake sensor counts. The measured pose and camera
    // determine each small turn and forward/reverse travel.
    static final double ANGLE_ENTRY_X=52.4, ANGLE_ENTRY_Y=47.1;
    static final double ANGLE_FIRST_SKEW=15.0;
    static final double ANGLE_CAPTURE_RANGE=13.0; // target planning range
    static final double ANGLE_COMMIT_RANGE=11.7; // deeper final stroke, estimated
    static final double ANGLE_SCOOP_POWER=.48, ANGLE_MIN_MOVING_POWER=.40;
    static final double ANGLE_SETTLE_SEC=.18;
    static final double ANGLE_SCOOP_FRONT=11.25, ANGLE_SCOOP_HALF=4.0;
    static final double ANGLE_WALL_MARGIN=.35, ANGLE_CAPTURE_HALF=2.6;
    static final double ANGLE_ROW_Y=WALL-1.75, ANGLE_FIRST_X=WALL-14.75;
    static final double ANGLE_BALL_SPACING=3.75;
    double angleNormal(){return side*90.0;}
    double angleHeading(double skew){return wrap(angleNormal()-skew);}
    double angleBallX(int n){return side*(ANGLE_FIRST_X+Math.min(3,Math.max(0,n))*ANGLE_BALL_SPACING);}
    double angleBallY(){return side*ANGLE_ROW_Y;}

    // The existing 18-inch chassis map and an estimated intake lip are
    // checked only for garden motions. No restrictions on other phases.
    double angleWallGap(double px,double py,double heading){
        double a=Math.toRadians(heading),ux=Math.cos(a),uy=Math.sin(a);
        double e=extent(heading);
        double gap=Math.min(WALL-Math.abs(px)-e,WALL-Math.abs(py)-e);
        for(int sign:new int[]{-1,1}){
            double sx=px+ux*ANGLE_SCOOP_FRONT-sign*uy*ANGLE_SCOOP_HALF;
            double sy=py+uy*ANGLE_SCOOP_FRONT+sign*ux*ANGLE_SCOOP_HALF;
            gap=Math.min(gap,Math.min(WALL-Math.abs(sx),WALL-Math.abs(sy)));
        }
        return gap;
    }
    boolean anglePoseFits(double px,double py,double heading){
        return fits(side,px,py,heading)&&angleWallGap(px,py,heading)>=ANGLE_WALL_MARGIN-1e-6;
    }
    boolean angleTurnFits(double px,double py,double from,double to){
        if(!navTurnFits(px,py,from,to))return false;
        double delta=wrap(to-from);
        int samples=Math.max(1,(int)Math.ceil(Math.abs(delta)/2.0));
        for(int i=0;i<=samples;i++)
            if(!anglePoseFits(px,py,wrap(from+delta*i/samples)))return false;
        return true;
    }
    boolean angleLineFits(double px,double py,double heading,double distance){
        double a=Math.toRadians(heading);
        double tx=px+distance*Math.cos(a),ty=py+distance*Math.sin(a);
        return anglePoseFits(px,py,heading)&&anglePoseFits(tx,ty,heading)
                && navSegmentFits(px,py,tx,ty,heading);
    }
    boolean angleBackFits(double px,double py,double heading,double distance){
        if(distance<=0)return false;
        double a=Math.toRadians(heading);
        double tx=px-distance*Math.cos(a),ty=py-distance*Math.sin(a);
        return fits(side,px,py,heading) && angleWallGap(px,py,heading)>=0 &&
                anglePoseFits(tx,ty,heading) && navSegmentFits(px,py,tx,ty,heading);
    }
    // Maximum straight travel allowed by the estimated intake footprint.
    double angleForwardRoom(double px,double py,double heading,double wanted){
        if(wanted<=0 || !anglePoseFits(px,py,heading))return 0;
        if(angleLineFits(px,py,heading,wanted))return wanted;
        double lo=0,hi=wanted;
        for(int i=0;i<10;i++){
            double mid=(lo+hi)*.5;
            if(angleLineFits(px,py,heading,mid))lo=mid;else hi=mid;
        }
        return lo;
    }

    static final class AngleScoopPlan {
        final double back,heading,advance,score;
        AngleScoopPlan(double b,double h,double a,double s){back=b;heading=h;advance=a;score=s;}
    }

    // Bounded garden-local geometric search. Prefer no reverse and a
    // small IMU turn. A short reverse is used only if that is necessary
    // for the next pollen to enter the intake corridor.
    AngleScoopPlan planAngledScoop(double px,double py,double ph,double bx,double by,int picked){
        AngleScoopPlan best=null;
        double a=Math.toRadians(ph),ux=Math.cos(a),uy=Math.sin(a);
        for(double back:new double[]{0,2,3,4,5,6,8}){
            if(back>0&&!angleBackFits(px,py,ph,back))continue;
            double rx=px-back*ux,ry=py-back*uy;
            for(int skew=-3;skew<=32;skew++){
                double hh=angleHeading(skew),turn=Math.abs(wrap(hh-ph));
                if(turn>22 || !angleTurnFits(rx,ry,ph,hh))continue;
                double r=Math.toRadians(hh),dx=bx-rx,dy=by-ry;
                double along=dx*Math.cos(r)+dy*Math.sin(r);
                double lateral=-dx*Math.sin(r)+dy*Math.cos(r);
                if(Math.abs(lateral)>ANGLE_CAPTURE_HALF || along<ANGLE_CAPTURE_RANGE-1.2)continue;
                double forward=Math.max(.30,along-ANGLE_CAPTURE_RANGE);
                if(forward>26 || !angleLineFits(rx,ry,hh,forward))continue;
                // Camera or row estimate supplies the target, not a
                // preprogrammed sequence of angles. Favor nearer small turns.
                double score=back+forward+.14*turn+.36*Math.abs(lateral)
                        +(picked==0?.20*Math.abs(skew-ANGLE_FIRST_SKEW):0);
                if(best==null || score<best.score)best=new AngleScoopPlan(back,hh,forward,score);
            }
        }
        return best;
    }
    // Select a single remaining target; prefer a visible ball inboard of
    // the cluster and keep the current target until pickup/replan.
    Ball angleSelectBall(Frame f,boolean fresh,GardenCounter counter,Set<Integer> finished,int locked){
        if(!fresh||f==null)return null;
        Ball best=null;double score=-Double.MAX_VALUE;
        for(Ball b:f.balls){
            if(finished.contains(b.id)||counter.countedCameraIds.contains(b.id))continue;
            double bottom=b.r.y+b.r.height;
            if(counter.passage.occupied && bottom>=475 && b.id!=locked)continue;
            double s=bottom-.17*Math.abs(b.x-CENTER)-.10*(b.x-CENTER)+(b.id==locked?45:0);
            if(s>score){score=s;best=b;}
        }
        return best;
    }
    // The camera bearing intersects the nominal wall-side row; this is an
    // estimate, not a calibrated range. Blend with the coordinate prior to
    // avoid sending the robot after a bad contour or reflection.
    double angleEstimatedTargetX(Ball b,int n){
        double nominal=angleBallX(n);
        if(b==null)return nominal;
        double a=Math.toRadians(wrap(h+gardenCameraAngle(b)));
        if(side*Math.sin(a)<.30)return nominal;
        double est=x+(angleBallY()-y)*Math.cos(a)/Math.sin(a);
        if(!Double.isFinite(est)||side*est<WALL-22||side*est>WALL-1.0)return nominal;
        return nominal+.65*clip(est-nominal,6.0);
    }

    boolean angleEntryReady(){
        return fits(side,x,y,h)&&side*x>=ANGLE_ENTRY_X-4.0
                && side*y>=ANGLE_ENTRY_Y-4.0 && side*y<=ANGLE_ENTRY_Y+4.0
                && Math.abs(wrap(h-angleHeading(ANGLE_FIRST_SKEW)))<=7.0;
    }
    boolean gardenTransitAngled(){
        robot.setIntake(0);
        gardenExitReason="ANGLED APPROACH TO GARDEN";
        final double heading=angleHeading(ANGLE_FIRST_SKEW);
        final double tx=side*ANGLE_ENTRY_X,ty=side*ANGLE_ENTRY_Y;
        final double deadline=Math.min(RETURN_DRIVE_END-3.5,
                gardenCollectionHardLimit()-(side==wallSide?.55:1.0));
        try{
            // Use the same mapped navigation and measured IMU pose as V19,
            // but an infield staging point, so no V20 forced right-angle turn.
            boolean reached=navigateTo(tx,ty,heading,deadline,"GARDEN - ANGLED STAGING");
            updatePose();
            if(!reached && active() && match.seconds()<deadline
                    && Math.hypot(x-tx,y-ty)<=4.0 && angleTurnFits(x,y,h,heading))
                navTurn(heading,deadline);
            updatePose();
            if(active() && angleEntryReady()){
                gardenExitReason="ANGLED GARDEN ENTRY READY";return true;
            }
            gardenExitReason="ANGLED ENTRY INCOMPLETE - "+navRoute;return false;
        }finally{
            robot.stopDrive();updatePose();gardenEntryEndSec=match.seconds();
            telemetry.addData("Garden approach",gardenExitReason);telemetry.update();
        }
    }

    // One feedback-driven scoop at a time. A confirmed count preempts
    // every other phase, including a retry. Always preserve return reserve.
    boolean collectAngled(){
        final int PLAN=0,BACK=1,TURN=2,FORWARD=3,DWELL=4,SECURE=5;
        GardenCounter counter=new GardenCounter();
        counter.deferAngledCamera=true;
        Set<Integer> finished=new HashSet<>();
        ElapsedTime timer=new ElapsedTime();
        final double hard=gardenCollectionHardLimit();
        // The full path search is expensive on the Control Hub. Estimate
        // return reserve once at entry and after confirmed pickups, not
        // every 0.6s while the chassis is settling or trying to break away.
        double deadline=dynamicCollectionLimit(hard);
        navCollectionDeadline=deadline;
        boolean reserveDirty=false;
        double nextRouteCheck=0;
        int phase=PLAN,previousCount=0,locked=-1,retries=0;
        int plannedCount=-1, scanIndex=0;
        double phaseStart=0,originX=x,originY=y,originH=h;
        double lastMotion=0,lastProgress=0,waitUntil=0,forwardGoal=0;
        double targetX=angleBallX(0),targetY=angleBallY();
        AngleScoopPlan plan=null;
        gardenExitReason="ANGLED SEARCH";
        robot.setIntake(RobotHardware.INTAKE_POWER);
        try{
            while(active() && match.seconds()<deadline){
                updatePose();
                double now=timer.seconds();
                if(reserveDirty && phase==PLAN && now>=nextRouteCheck &&
                        Math.abs(velocity)<2 && Math.abs(omega)<8){
                    robot.stopDrive();deadline=dynamicCollectionLimit(hard);
                    navCollectionDeadline=deadline;reserveDirty=false;
                    nextRouteCheck=timer.seconds()+1.2;
                    if(match.seconds()>=deadline)break;
                }
                double cm=sensor.getDistance(DistanceUnit.CM);
                int red=sensor.red(),green=sensor.green(),blue=sensor.blue();
                boolean yellow=red>blue*1.35&&green>blue*1.25&&red+green>=20;
                Frame f=vision==null?null:vision.frame;
                boolean fresh=f!=null&&f.number>0&&System.nanoTime()-f.updated<500000000L;
                counter.update(cm,threshold,now,yellow,f,fresh,phase==FORWARD,x,y,h);
                // Camera disappearance alone is NOT permission to stop.
                // Only promote its estimate after a real committed stroke
                // to the physical intake zone and a short intake dwell.
                if(phase==DWELL && now>=waitUntil && count==counter.total()){
                    double ar=Math.toRadians(h);
                    double dx=targetX-x,dy=targetY-y;
                    double ahead=dx*Math.cos(ar)+dy*Math.sin(ar);
                    double lateral=-dx*Math.sin(ar)+dy*Math.cos(ar);
                    if(ahead<=ANGLE_CAPTURE_RANGE+.45 && ahead>=8.0 &&
                            Math.abs(lateral)<=ANGLE_CAPTURE_HALF+1.0 &&
                            Math.hypot(x-originX,y-originY)>=.5)
                        counter.commitAngledCamera(now,f,fresh);
                }
                count=counter.total();
                telemetry.addData("Pollen passages",count+" / 3");
                telemetry.addData("Count sensor / camera / both","%d / %d / %d",counter.sensorOnly,counter.cameraOnly,counter.fused);
                telemetry.addData("Counter sensor cm / RGB","%.2f / %d %d %d",cm,red,green,blue);
                telemetry.addData("Counter state",counter.sensorState(now));
                telemetry.addData("Last pickup evidence",counter.lastEvidence);
                telemetry.addData("Camera estimate pending",counter.deferredCameraId>=0);
                telemetry.addData("Committed scoop remaining", "%.2f",
                        Math.max(0,forwardGoal-Math.hypot(x-originX,y-originY)));
                telemetry.addData("Angled target X / Y","%.2f / %.2f",targetX,targetY);
                telemetry.addData("Angled heading / clearance","%.1f / %.2f",h,angleWallGap(x,y,h));
                telemetry.addData("Garden deadline (match sec)","%.1f",deadline);
                if(count!=previousCount){
                    if(locked>=0)finished.add(locked);
                    previousCount=count;locked=-1;retries=0;plan=null;
                    scanIndex=Math.min(3,Math.max(count,scanIndex+1));
                    reserveDirty=count<TARGET_COUNT;
                    counter.resetAngledCamera(-1);
                    robot.stopDrive();waitUntil=now+(count>=TARGET_COUNT?.28:.08);
                    phase=count>=TARGET_COUNT?SECURE:PLAN;
                    phaseStart=now;
                }
                if(phase==SECURE){
                    state="COLLECT - SECURE THREE";robot.stopDrive();
                    if(now>=waitUntil)break;
                }else if(phase==PLAN){
                    state="COLLECT - ACQUIRE NEXT POLLEN";
                    robot.stopDrive();
                    if(now<waitUntil || (now-phaseStart<.35 && (Math.abs(velocity)>2 || Math.abs(omega)>8))){
                        report(targetX,targetY);sleep(15);continue;
                    }
                    Ball selected=angleSelectBall(f,fresh,counter,finished,-1);
                    locked=selected==null?-1:selected.id;
                    targetX=angleEstimatedTargetX(selected,scanIndex);targetY=angleBallY();
                    plan=planAngledScoop(x,y,h,targetX,targetY,count);
                    // A distorted/missing vision estimate must not stop
                    // collection. Retry the nominal row coordinate.
                    if(plan==null && selected!=null){
                        targetX=angleBallX(scanIndex);
                        plan=planAngledScoop(x,y,h,targetX,targetY,count);
                    }
                    plannedCount=count;
                    originX=x;originY=y;originH=h;phaseStart=now;
                    if(plan==null){
                        // No legal scoop from this pose: create a little
                        // clearance once, then reassess fresh camera data.
                        if(retries>=2 || !angleBackFits(x,y,h,4.0)){
                            gardenExitReason="NO REACHABLE ANGLED SCOOP";break;
                        }
                        retries++;
                        plan=new AngleScoopPlan(4.0,h,0,0);
                        phase=BACK;
                    }else phase=plan.back>.1?BACK:TURN;
                    lastMotion=now;lastProgress=0;
                    telemetry.addData("Scoop back / turn / forward","%.1f / %.1f / %.1f",plan.back,plan.heading,plan.advance);
                }else if(phase==BACK){
                    state="COLLECT - SHORT CLEARANCE BACKOFF";
                    double moved=Math.hypot(x-originX,y-originY);
                    if(moved>=plan.back-.25 || now-phaseStart>=1.1){
                        robot.stopDrive();
                        phase=plan.advance<=0?PLAN:TURN;
                        waitUntil=now+.08;phaseStart=now;
                    }else{
                        double err=wrap(originH-h);
                        drive(-.46,TURN_COMMAND_SIGN*clip(err*.032,.14));
                    }
                }else if(phase==TURN){
                    state="COLLECT - SMALL IMU RE-AIM";
                    if(Math.abs(velocity)>2){robot.stopDrive();report(targetX,targetY);sleep(15);continue;}
                    double err=wrap(plan.heading-h);
                    if(Math.abs(err)<=2.0 && Math.abs(omega)<8){
                        robot.stopDrive();
                        originX=x;originY=y;originH=h;phaseStart=now;
                        // Allow a gentle short creep beyond the estimated
                        // contact distance, but never beyond the wall margin.
                        double a=Math.toRadians(h);
                        double travel=(targetX-x)*Math.cos(a)+(targetY-y)*Math.sin(a)-ANGLE_COMMIT_RANGE;
                        forwardGoal=angleForwardRoom(x,y,h,Math.max(.55,travel)+.85);
                        counter.resetAngledCamera(locked);
                        phase=FORWARD;lastMotion=now;lastProgress=0;
                    }else if(now-phaseStart>1.0 || !angleTurnFits(x,y,h,plan.heading)){
                        robot.stopDrive();phase=PLAN;waitUntil=now+.10;
                        if(++retries>2){gardenExitReason="RE-AIM BLOCKED";break;}
                    }else if(Math.abs(err)<=2.0)robot.stopDrive();
                    else{
                        double p=Math.copySign(Math.min(.40,Math.max(.13,Math.abs(err)*.035)),err);
                        drive(0,TURN_COMMAND_SIGN*p);
                    }
                }else if(phase==FORWARD){
                    state="COLLECT - ANGLED GENTLE SCOOP";
                    double a=Math.toRadians(originH);
                    double moved=(x-originX)*Math.cos(a)+(y-originY)*Math.sin(a);
                    if(moved>lastProgress+.20){lastProgress=moved;lastMotion=now;}
                    double remaining=Math.max(0,forwardGoal-moved);
                    double room=angleForwardRoom(x,y,h,remaining+3.0);
                    double err=wrap(plan.heading-h);
                    if(remaining<=.30 || room<=.25 || now-lastMotion>1.0 ||
                            now-phaseStart>3.2 || plannedCount!=count){
                        robot.stopDrive();phase=DWELL;waitUntil=now+ANGLE_SETTLE_SEC;
                    }else{
                        // Do not use low camera pixels/early disappearance
                        // to throttle before contact. Maintain usable torque
                        // and only brake for the true intake/chassis clearance.
                        double power=remaining>5?.60:ANGLE_SCOOP_POWER;
                        if(remaining<2.0)power=Math.min(power,ANGLE_MIN_MOVING_POWER);
                        if(now-lastMotion>.25 && Math.abs(velocity)<2.0 && remaining>.85)
                            power=Math.max(power,.48);
                        // End-of-stroke braking, with a usable motor floor.
                        double cap=speedLimit(Math.min(Math.max(0,room-.18),remaining+.25),DECEL)/TOP_SPEED;
                        double floor=room>1.15?.30:.17;
                        power=Math.min(power,Math.max(floor,cap));
                        if(velocity>Math.max(floor,cap)*TOP_SPEED+2.0)
                            robot.stopDrive();
                        else if(anglePoseFits(x,y,h)){
                            double steer=TURN_COMMAND_SIGN*clip(err*.028,.10);
                            if(!gardenAdvance(power,steer,plan.heading) && !active())break;
                        }else robot.stopDrive();
                        telemetry.addData("Pickup power / remaining","%.2f / %.2f",power,remaining);
                    }
                }else if(phase==DWELL){
                    state="COLLECT - CONFIRM SCOOP";robot.stopDrive();
                    if(now>=waitUntil){
                        // A completed approach with no visible ball can
                        // mean the blocked sensor missed a real pickup.
                        // Try the neighboring row position instead of
                        // repeatedly driving at the same empty coordinate.
                        // This changes only the search target, NEVER count.
                        double ar=Math.toRadians(h);
                        double dx=targetX-x,dy=targetY-y;
                        double ahead=dx*Math.cos(ar)+dy*Math.sin(ar);
                        double lateral=-dx*Math.sin(ar)+dy*Math.cos(ar);
                        boolean targetVisible=false;
                        if(fresh && f!=null)for(Ball b:f.balls)
                            if(b.id==locked)targetVisible=true;
                        if(ahead<=ANGLE_CAPTURE_RANGE+.45 &&
                                Math.abs(lateral)<=ANGLE_CAPTURE_HALF+1.0 &&
                                !targetVisible && scanIndex<3){
                            scanIndex++;
                            retries=0;
                        }
                        if(++retries>2 || deadline-match.seconds()<1.0){
                            gardenExitReason="SCOOP NOT CONFIRMED";break;
                        }
                        // Replan from the stopped pose first. If the next
                        // turn needs clearance, the scoop planner will request
                        // it. Do not automatically retreat after a failed count.
                        phase=PLAN;phaseStart=now;waitUntil=now+.06;
                        counter.resetAngledCamera(-1);
                    }
                }
                report(targetX,targetY);sleep(15);
            }
        }finally{
            robot.stopDrive();robot.setIntake(0);updatePose();
            gardenCollectionEndSec=match.seconds();
            if(count>=TARGET_COUNT)gardenExitReason="THREE COUNTED";
            else if(!active())gardenExitReason="STOPPED OR INVALID POSE";
            else if("ANGLED SEARCH".equals(gardenExitReason))gardenExitReason="ANGLED WINDOW ENDED - "+count+" COUNTED";
            telemetry.addData("Garden result",gardenExitReason);telemetry.update();
        }
        return active() && count>=TARGET_COUNT;
    }


    boolean collectRow(double startX,double endX,double rowY,double rowHeading){
        GardenCounter counter=new GardenCounter(); ElapsedTime timer=new ElapsedTime();
        double dir=Math.cos(Math.toRadians(rowHeading));
        // rowY and endX are the approved search coordinates, not the
        // transit lane. Preserve the original infield recovery reference.
        final double transitY=Math.copySign(ROW,rowY);
        // Begin closing toward the requested lane immediately with the
        // existing shallow steering cap. Camera pickup and recovery then
        // retain their original behavior.
        final double parallelY=rowY;
        boolean parallelApproach=side*x<GARDEN_VISION_X;
        telemetry.addData("Garden search endpoint X/Y (in)","%.2f / %.2f",endX,rowY);
        boolean forward=true; double switchAt=-1, pickupUntil=-1, lastSeen=-10;
        double aim=rowHeading; int lastId=-1, lastCount=count;
        double backupX=0, backupStarted=0, closeSince=-1;
        double closeX=x, closeY=y, lastNear=-10;
        double progressX=x, progressY=y, lastMotion=0;
        double straightenUntil=-1, secureUntil=-1;
        boolean correctingStall=false, recoverAfterSecure=false;
        boolean recovering=false, precision=false, nearAttempt=false;
        // Keep the tested return route intact; use only a modest portion of
        // the spare time for additional pickups (less on the longer route).
        final double originalLimit=gardenCollectionHardLimit();
        gardenExitReason="SEARCHING";
        double deadline=originalLimit,nextRouteCheck=0;
        navCollectionDeadline=deadline;
        final double inward=-Math.signum(rowY)*dir;
        int scanPhase=0, scanAttempts=0; double scanBase=0, scanStart=0, huntHeading=0, huntX=0, huntY=0;
        int scanFrame=0; boolean scanSettled=false;
        int approachBlocked=0;
        int failedId=-1;
        double avoidUntil=-1,lastTargetX=Double.NaN,lastTargetY=Double.NaN;
        boolean extraRecoveryRoom=false,lastTargetInfield=false;
        robot.setIntake(RobotHardware.INTAKE_POWER);
        try {
            while(active() && match.seconds()<deadline){
                updatePose(); double now=timer.seconds();
                if(now>=nextRouteCheck && Math.abs(velocity)<2 && Math.abs(omega)<8){
                    // The route search is CPU work, never run it while the
                    // robot is driving: the live map/braking loop stays responsive.
                    robot.stopDrive();
                    deadline=dynamicCollectionLimit(originalLimit);
                    navCollectionDeadline=deadline;nextRouteCheck=now+.60;
                    if(match.seconds()>=deadline)break;
                }
                if(Math.hypot(x-progressX,y-progressY)>=.45){
                    progressX=x;progressY=y;lastMotion=now;
                    // During the first approach, finish a short straightening
                    // window even after motion resumes; avoid immediately
                    // steering back into the same map-limited heading.
                    if(!recovering && now>=straightenUntil){
                        correctingStall=false;straightenUntil=-1;
                    }
                }
                double cm=sensor.getDistance(DistanceUnit.CM);
                int red=sensor.red(), green=sensor.green(), blue=sensor.blue();
                boolean yellow=red>blue*1.35 && green>blue*1.25 && red+green>=20;
                Frame f=vision==null?null:vision.frame;
                boolean fresh=f!=null && f.number>0 && System.nanoTime()-f.updated<500000000L;
                // Camera evidence is accepted only on forward intake approaches,
                // never during reverse recovery or stationary side scans.
                boolean collectingForward=forward && !recovering && (scanPhase==0 || scanPhase==3);
                counter.update(cm,threshold,now,yellow,f,fresh,collectingForward,x,y,h);
                count=counter.total();
                telemetry.addData("Counter sensor cm / RGB","%.2f / %d %d %d",cm,red,green,blue);
                telemetry.addData("Counter state",counter.sensorState(now));
                telemetry.addData("Pollen passages",count+" / 3");
                telemetry.addData("Count sensor / camera / both","%d / %d / %d",
                    counter.sensorOnly,counter.cameraOnly,counter.fused);
                telemetry.addData("Last pickup evidence",counter.lastEvidence);
                telemetry.addData("Garden deadline (match sec)","%.1f",deadline);
                if(count>0)precision=true;
                if(count!=lastCount){
                    scanAttempts=0;lastCount=count;lastId=-1;pickupUntil=-1;
                    // A new sensor/camera pickup event: reassess the remaining balls.
                    failedId=-1;avoidUntil=-1;extraRecoveryRoom=false;lastTargetInfield=false;
                    lastTargetX=Double.NaN;lastTargetY=Double.NaN;
                    lastSeen=-10;lastNear=-10;closeSince=-1;nearAttempt=false;
                    recoverAfterSecure=false;secureUntil=-1;switchAt=-1;
                    recovering=false;forward=true;scanPhase=0;
                    lastMotion=now;progressX=x;progressY=y;
                    correctingStall=false;straightenUntil=-1;
                    // The third counted ball must clear the rollers
                    // before the return reverses. No pause after the first two.
                    if(count>=3)secureUntil=now+.35;
                }
                if(secureUntil>=0){
                    state=count>=3?"COLLECT - SECURE THREE":"COLLECT - FINISH SCOOP";
                    robot.stopDrive(); // Intake remains on.
                    if(now<secureUntil){report(x,y);sleep(15);continue;}
                    secureUntil=-1;
                    if(count>=3)break;
                    if(recoverAfterSecure){
                        recovering=true;forward=false;backupX=x;backupStarted=now;
                        switchAt=-1;lastId=-1;pickupUntil=-1;closeSince=-1;
                        lastNear=-10;nearAttempt=false;straightenUntil=-1;
                    }
                    recoverAfterSecure=false;
                }
                if(count>=3)break;
                Ball best=null; double score=-Double.MAX_VALUE;
                // Preserve V10 exactly until the first confirmed pickup or
                // first recovery. Adaptive choices matter after scattering.
                boolean adaptive=count>0 || scanAttempts>0;
                if(fresh && (forward || scanPhase!=0)){
                    for(Ball ball:f.balls){
                        // Avoid repeatedly targeting an already-held ball clipped
                        // by the bottom edge, but keep tracking an active pickup.
                        if(counter.countedCameraIds.contains(ball.id))continue;
                        if(counter.passage.occupied && ball.y>=ENTRY_Y && Math.abs(ball.x-CENTER)<HALF_WIDTH
                            && ball.r.y+ball.r.height>=475 && ball.id!=lastId)continue;
                        double value=adaptive
                                ?adaptivePollenScore(ball,f,rowHeading,inward,lastId,
                                    nearAttempt && now-lastNear<.65,failedId,avoidUntil,now)
                                :ball.r.y+ball.r.height-.30*Math.abs(ball.x-CENTER)+(ball.id==lastId?15:0);
                        if(value>score){score=value;best=ball;}
                    }
                }
                // After a stalled pickup, inspect both sides using the same pose estimate.
                // Prefer the open-field side first; mirror the scan for BLUE.
                if(scanPhase!=0){
                    if(scanPhase==1 || scanPhase==2){
                        double targetHeading=gardenLimitHeading(wrap(scanBase+inward*(scanPhase==1?30:-30)),rowHeading);
                        double err=wrap(targetHeading-h);
                        state=scanPhase==1?"COLLECT - SCAN INFIELD":"COLLECT - SCAN OTHER SIDE";
                        if(Math.abs(err)>4 && now-scanStart<.70){
                            drive(0,TURN_COMMAND_SIGN*clip(err*.025,.48));
                            report(x,y);sleep(15);continue;
                        }
                        robot.stopDrive();
                        if(!scanSettled){scanSettled=true;scanFrame=f==null?0:f.number;scanStart=now-.70;continue;}
                        if(now-scanStart<.90 && (!fresh || f.number<=scanFrame)){report(x,y);sleep(15);continue;}
                        if(fresh && f.number>scanFrame && best!=null){
                            double angle=gardenCameraAngle(best);
                            huntHeading=wrap(h+angle);huntX=x;huntY=y;scanPhase=3;scanStart=now;
                            lastId=best.id;
                        }else if(scanPhase==1){scanPhase=2;scanSettled=false;scanStart=now;scanFrame=f==null?0:f.number;}
                        else {scanPhase=4;scanStart=now;}
                        continue;
                    }
                    if(scanPhase==3){
                        state="COLLECT - SIDE PICKUP";
                        if(best!=null){
                            double angle=gardenCameraAngle(best);
                            huntHeading=wrap(h+clip(angle,25));lastId=best.id;
                        }
                        double err=wrap(gardenLimitHeading(huntHeading,rowHeading)-h);
                        if(now-scanStart<1.1 && Math.hypot(x-huntX,y-huntY)<12){
                            double approach=gardenPickupPower(best,.48);
                            if(best==null)approach=gardenCornerPickupPower((endX-x)*dir,approach);
                            if(Math.abs(err)>18)approach=Math.min(approach,.28);
                            telemetry.addData("Pickup drive power","%.2f",approach);
                            drive(approach,TURN_COMMAND_SIGN*clip(err*.030,.20));report(x,y);sleep(15);continue;
                        }
                        scanPhase=4;scanStart=now;robot.stopDrive();continue;
                    }
                    state="COLLECT - RESUME ROW";
                    double err=wrap(rowHeading-h);
                    if(Math.abs(err)>4 && now-scanStart<1.3){drive(0,TURN_COMMAND_SIGN*clip(err*.025,.48));report(x,y);sleep(15);continue;}
                    robot.stopDrive();scanPhase=0;lastMotion=now;progressX=x;progressY=y;lastSeen=-10;pickupUntil=-1;switchAt=-1;continue;
                }
                // Retain V10's fast first approach; subsequent targets are
                // ranked by proximity, steering reachability and isolation.
                boolean initialApproach=count==0 && scanAttempts==0;
                double target=forward?endX:startX;
                double remaining=(target-x)*dir*(forward?1:-1);
                double rowCorrection=clip((rowY-y)*dir*(forward?1:-1)*6.5,30);
                if(best!=null)precision=true;
                double desired=wrap(rowHeading+rowCorrection), power=forward
                        ?(initialApproach?(precision?.57:(fresh?.78:.55)):(precision?.52:(fresh?.72:.48)))
                        :-.35;
                telemetry.addData("Selected pollen ID",best==null?-1:best.id);
                if(best==null)telemetry.addData("Adaptive target score","NO TARGET");
                else telemetry.addData("Adaptive target score","%.1f",score);
                telemetry.addData("Failed target preference",now<avoidUntil?failedId:-1);
                telemetry.addData("Collection speed",precision?"PRECISION":(fresh?"FAST SEARCH":"CAMERA WAIT - SLOW"));
                if(best!=null){
                    // A genuinely different target gets its own pickup
                    // attempt timer. Do not reset on minor contour/ID jitter.
                    if(adaptive && lastId>=0 && best.id!=lastId &&
                            Double.isFinite(lastTargetX) &&
                            Math.hypot(best.x-lastTargetX,best.y-lastTargetY)>60){
                        closeSince=-1;lastNear=-10;nearAttempt=false;pickupUntil=-1;
                    }
                    lastId=best.id;lastSeen=now;
                    lastTargetX=best.x;lastTargetY=best.y;
                    double angle=gardenCameraAngle(best);
                    // Use the camera bearing, not an invented camera range. The
                    // lane controller closes the wall gap even when a ball sits
                    // at the extreme wall-side edge of the image.
                    aim=wrap(h+angle);
                    double cameraOffset=clip(wrap(aim-rowHeading),26);
                    double wallError=Math.abs(rowY)-Math.abs(y);
                    boolean near=best.r.y+best.r.height>=ENTRY_Y;
                    boolean aligned=Math.abs(best.x-CENTER)<HALF_WIDTH;
                    // Use V7's optical center and coordinate lane, not V8's
                    // uncalibrated intake offset. Keep the chassis moving.
                    // Only chase farther off the row after a genuine attempt
                    // or confirmed pickup; otherwise stay parallel to the wall.
                    boolean looseBall=adaptive && cameraOffset*inward>7
                            && Math.abs(y)<=Math.abs(rowY)+.20;
                    lastTargetInfield=looseBall;
                    if(looseBall)
                        // Pursue the selected infield ball without steering
                        // back to the perimeter at the same time. The normal
                        // footprint and braking limits remain in force.
                        desired=wrap(rowHeading+clip(.92*cameraOffset,26));
                    else if(wallError>1.0)
                        desired=wrap(rowHeading+clip(rowCorrection+.25*cameraOffset,30));
                    else if(initialApproach && !near)
                        // Once near the wall lane, prefer parallel travel
                        // rather than chasing a distant optical bearing.
                        desired=wrap(rowHeading+clip(.15*cameraOffset+.85*rowCorrection,12));
                    else
                        desired=wrap(rowHeading+clip(.45*cameraOffset+.85*rowCorrection,24));
                    power=gardenPickupPower(best,initialApproach?.68:.60);
                    if(near){
                        if(closeSince<0){closeSince=now;closeX=x;closeY=y;}
                        nearAttempt=true;lastNear=now;
                        if(aligned)pickupUntil=now+.65;
                    }else if(now-lastNear>.75){closeSince=-1;nearAttempt=false;}
                    state=looseBall?"VISION - PURSUE INFIELD POLLEN"
                            :(adaptive?"VISION - BEST REACHABLE POLLEN":"VISION - AIM AND COLLECT");
                    telemetry.addData("Ball pixel / field bearing","%.0f / %.1f",best.x,aim);
                }else if(forward && now<pickupUntil && now-lastSeen<.70){
                    // Keep pursuing the scoop path even if the ball falls
                    // below the camera view for the last few inches.
                    desired=lastTargetInfield
                            ?wrap(rowHeading+clip(wrap(aim-rowHeading)*.92,26))
                            :wrap(rowHeading+clip(wrap(aim-rowHeading)*.45+rowCorrection*.75,24));
                    power=PICKUP_ALIGNED_POWER;
                    state="VISION - FINISH PICKUP";
                }else{
                    state=forward?(precision?"COLLECT - ROW SEARCH":"COLLECT - FAST SEARCH"):"COLLECT - BACKUP";
                    if(now-lastNear>.75){closeSince=-1;nearAttempt=false;}
                }
                // During the first few inches along the perimeter, use only
                // coordinates and the IMU. Don't zigzag toward distant balls.
                // Camera proximity can take over early if pollen lies closer
                // than expected; no blind drive into a detected nearby ball.
                if(parallelApproach && (side*x>=GARDEN_VISION_X || count>0 ||
                        scanAttempts>0 || (best!=null &&
                        best.r.y+best.r.height>=GARDEN_VISION_BOTTOM)))
                    parallelApproach=false;
                if(parallelApproach && forward && !recovering){
                    desired=wrap(rowHeading+clip((parallelY-y)*dir*4.0,3.0));
                    state="COLLECT - PARALLEL COORDINATE APPROACH";
                }
                telemetry.addData("Garden steering",parallelApproach?"COORDINATES / IMU":"CAMERA / IMU");
                // A low image detection alone is not a failed pickup. Require
                // a sustained close approach with real travel, or a genuine
                // stationary stall. First try straightening rather than
                // backing away from visible but still distant pollen.
                double pickupTravel=Math.hypot(x-closeX,y-closeY);
                boolean pickupFailed=closeSince>=0 && now-closeSince>=1.45
                        && pickupTravel>=4.0;
                // The camera's near threshold can be crossed well before
                // a ball enters the scoop. For the first approach, wait for
                // closer visual evidence or actual forward pickup travel
                // before classifying a stationary moment as a failed scoop.
                // These are image/progress heuristics, not a range measurement.
                boolean firstScoopCommitted=nearAttempt && closeSince>=0 &&
                        (pickupTravel>=3.0 || (best!=null &&
                                best.r.y+best.r.height>=425));
                // Until a first ball is actually counted, even a retry must
                // demonstrate a committed scoop rather than just seeing a ball.
                boolean actualPickupAttempt=nearAttempt && (count>0 || firstScoopCommitted);
                boolean stalled=now-lastMotion>=
                        (count==0 && !actualPickupAttempt?PICKUP_FIRST_STALL_SEC:1.0);
                // If a visible ball is still ahead and the chassis has stopped
                // making progress, try one brief, stronger straight approach
                // before reversing. This is a retry, not permission to bypass
                // the field footprint/braking checks.
                telemetry.addData("First scoop committed",firstScoopCommitted);
                telemetry.addData("Seconds without progress","%.2f",now-lastMotion);
                boolean rowRetry=stalled && best!=null && remaining>1.5 &&
                        !lastTargetInfield && Math.abs(wrap(h-rowHeading))<18;
                boolean correctionRunning=correctingStall && now<straightenUntil;
                if(forward && !recovering && switchAt<0 && (stalled || pickupFailed) && !correctionRunning){
                    if(stalled && (!actualPickupAttempt || rowRetry) && !correctingStall){
                        correctingStall=true;
                        straightenUntil=now+(count==0 && !actualPickupAttempt
                                ?PICKUP_FIRST_RETRY_SEC:(rowRetry?.62:.65));
                    }else if(pickupFailed || (stalled && (actualPickupAttempt ||
                            (correctingStall && now>=straightenUntil)))){
                        if(actualPickupAttempt){
                            failedId=lastId;avoidUntil=now+2.2;
                            extraRecoveryRoom=count>=2 || gardenNeedsInfieldRoom(f,fresh,rowHeading,inward);
                            secureUntil=now+.35;recoverAfterSecure=true;
                            robot.stopDrive();report(x,y);sleep(15);continue;
                        }
                        extraRecoveryRoom=adaptive && gardenNeedsInfieldRoom(f,fresh,rowHeading,inward);
                        recovering=true;backupX=x;backupStarted=now;
                        forward=false;switchAt=-1;lastId=-1;pickupUntil=-1;
                        closeSince=-1;lastNear=-10;straightenUntil=-1;
                    }
                }
                if(forward && !recovering && straightenUntil>=now){
                    desired=rowHeading;power=initialApproach
                            ?(nearAttempt?PICKUP_ALIGNED_POWER:.58):.55;
                    if(best!=null)
                        power=gardenRetryPower(best,power,velocity,lastTargetInfield);
                    state="COLLECT - STRAIGHTEN AND ADVANCE";
                }
                if(recovering){
                    state="COLLECT - SHORT RECOVERY";
                    // Back straight enough to reacquire the ball; do not
                    // waste the pickup window spinning against the wall.
                    // Bias a short reverse slightly inward so a ball pushed
                    // to the corner has room to roll back toward the intake.
                    double retreatOffset=clip((transitY-y)*dir*(-1)*5,extraRecoveryRoom?22:16);
                    desired=gardenLimitHeading(wrap(rowHeading+retreatOffset),rowHeading);power=-.52;
                    double retreatDistance=extraRecoveryRoom?6.0:4.5;
                    double retreatTime=extraRecoveryRoom?.85:.70;
                    if((backupX-x)*dir>=retreatDistance || now-backupStarted>=retreatTime){
                        robot.stopDrive(); recovering=false; forward=true;
                        lastMotion=now; progressX=x; progressY=y; switchAt=-1; lastId=-1; pickupUntil=-1;
                        nearAttempt=false;lastNear=-10;closeSince=-1;
                        correctingStall=false;straightenUntil=-1;extraRecoveryRoom=false;lastTargetInfield=false;
                        // Reacquire visible alternatives immediately. If the
                        // fresh image is empty, look infield after one miss;
                        // only then look to the other side if necessary.
                        scanAttempts++;
                        boolean visible=fresh && !f.balls.isEmpty();
                        double scanRoom=Math.abs(wrap(gardenLimitHeading(wrap(rowHeading+30),rowHeading)-rowHeading));
                        if((scanAttempts>=2 || (scanAttempts>=1 && fresh))
                                && !visible && scanRoom>=10 && deadline-match.seconds()>1.4){
                            scanPhase=1;scanSettled=false;scanBase=rowHeading;scanStart=now;scanFrame=f==null?0:f.number;
                        }
                        sleep(40);
                        // Reassess the forward view before spending time on a side scan.
                        Frame after=vision==null?null:vision.frame;
                        if(scanPhase==1 && after!=null && System.nanoTime()-after.updated<250000000L && after.number>scanFrame){
                            for(Ball candidate:after.balls){
                                // Any reachable forward or infield target is
                                // enough to skip the stationary side scan.
                                double aimNow=wrap(h+gardenCameraAngle(candidate));
                                if(Math.abs(wrap(aimNow-gardenLimitHeading(aimNow,rowHeading)))<12){
                                    scanPhase=0;break;
                                }
                            }
                        }
                        continue;
                    }
                    drive(power,TURN_COMMAND_SIGN*clip(wrap(desired-h)*.030,.18));
                    report(backupX-dir*6,rowY);sleep(15);continue;
                }
                if(forward && remaining<=.35 && switchAt<0 && count<3){
                    // Give a close corner ball a short intake dwell without
                    // driving into the corner or turning in place.
                    if(switchAt<0)switchAt=now+.45;
                    robot.stopDrive();
                }
                if(remaining<=.35 && switchAt<0)switchAt=now+.45;
                if(switchAt>=0){
                    robot.stopDrive();
                    if(now>=switchAt){
                        if(forward){
                            // The same corner attempt should not monopolize
                            // the next choice when an easier ball is visible.
                            failedId=lastId;avoidUntil=now+2.2;
                            extraRecoveryRoom=count>=2 || gardenNeedsInfieldRoom(f,fresh,rowHeading,inward);
                            recovering=true;backupX=x;backupStarted=now;forward=false;
                        }else forward=true;
                        switchAt=-1;lastId=-1;pickupUntil=-1;closeSince=-1;
                        lastNear=-10;nearAttempt=false;straightenUntil=-1;correctingStall=false;
                    }
                }
                else {
                    // Smoothly flatten the heading as the wheels reach the
                    // wall-side lane. The footprint-aware limit leaves room
                    // for corners instead of suppressing wall-side steering
                    // several inches too early.
                    desired=gardenLimitHeading(desired,rowHeading);
                    if(forward){
                        if(best==null || best.r.y+best.r.height<PICKUP_SLOW_START_Y)
                            power=gardenCornerPickupPower(remaining,power);
                        power=Math.min(power,Math.max(.15,speedLimit(remaining,DECEL)/TOP_SPEED));
                    }
                    double e=wrap(desired-h);
                    if(Math.abs(e)>14)power=Math.copySign(Math.min(Math.abs(power),.34),power);
                    telemetry.addData("Pickup drive power","%.2f",power);
                    boolean accepted=forward?gardenAdvance(power,TURN_COMMAND_SIGN*clip(e*.032,.24),rowHeading)
                            :drive(power,TURN_COMMAND_SIGN*clip(e*.032,.24));
                    // If the map rejects repeated steering commands on the
                    // initial distant approach, straighten promptly instead
                    // of waiting for a full stall and triggering a reverse.
                    // All original footprint and braking checks still apply.
                    if(initialApproach && forward && !actualPickupAttempt && active()){
                        approachBlocked=accepted?0:approachBlocked+1;
                        if(approachBlocked>=3 && !correctingStall){
                            correctingStall=true;straightenUntil=now+PICKUP_FIRST_RETRY_SEC;
                            approachBlocked=0;
                        }
                    }else approachBlocked=0;
                }
                telemetry.addData("Camera",fresh?"LIVE":"NO FRESH FRAME - ROW SEARCH");
                telemetry.addData("Visible pollen",fresh?f.balls.size():0);
                telemetry.addData("Collection wall clearance (estimated)","%.2f",WALL-Math.abs(y)-extent(h));
                telemetry.addData("Collection lane Y",rowY);
                telemetry.addData("Garden search endpoint X/Y (in)","%.2f / %.2f",endX,rowY);
                telemetry.addData("Sensor cm",cm);report(target,rowY);sleep(15);
            }
        }finally{robot.stopDrive();robot.setIntake(0);updatePose();
            gardenCollectionEndSec=match.seconds();
            gardenExitReason=count>=3?"THREE COUNTED":!active()?"STOPPED OR INVALID POSE":"SEARCH WINDOW ENDED - "+count+" COUNTED";
            telemetry.addData("Garden result",gardenExitReason);telemetry.update();
        }
        // Only exit the scoop lane if we moved toward the perimeter.
        // Existing V6 transit and final IMU alignment run after this method.
        // The scoring return planner handles clearance itself. Do not first
        // make a separate wall-clearance trip and then turn back to the garden.
        // R5: both parking and shooting return plan from the measured collection stop.
        return active() && count>=3;
    }
    // BIOBUZZ official marker groups (manual Figure 9-17).
    int llGroupStart(){
        return alliance==0?(top?30:34):(top?42:38);
    }

    static final class HiveAim {
        final double tx,ty;
        final String tags;
        final int group, count;
        HiveAim(double tx,double ty,String tags,int group,int count){
            this.tx=tx;this.ty=ty;this.tags=tags;this.group=group;this.count=count;
        }
    }

    HiveAim readHiveAim(){
        llVisibleTags="NONE";llFrameAgeMs=-1;
        if(limelight==null){llDetectionStatus="CAMERA UNAVAILABLE";return null;}
        try{return readHiveAimInternal();}
        catch(RuntimeException ex){
            llInitError=String.valueOf(ex.getMessage());
            llVisibleTags="READ ERROR";
            llDetectionStatus="READ ERROR: "+llInitError;
            return null;
        }
    }

    // Decode BOTH strips for the selected alliance. The robot's starting
    // side still determines navigation; a camera observation never changes it.
    HiveAim readHiveAimInternal(){
        LLResult result=limelight.getLatestResult();
        if(result==null){llDetectionStatus="NO CAMERA RESULT";return null;}
        llFrameAgeMs=(long)result.getStaleness();
        if(llFrameAgeMs<0 || llFrameAgeMs>LL_MAX_FRAME_AGE_MS){
            llDetectionStatus="STALE CAMERA RESULT";return null;
        }
        List<LLResultTypes.FiducialResult> tags=result.getFiducialResults();
        if(!result.isValid() || tags==null || tags.isEmpty()){
            llDetectionStatus="NO APRILTAG DETECTION";return null;
        }
        int first=alliance==0?30:38, expected=llGroupStart();
        double[][] tx=new double[2][4],ty=new double[2][4];
        for(int i=0;i<2;i++){Arrays.fill(tx[i],Double.NaN);Arrays.fill(ty[i],Double.NaN);}
        Set<Integer> visible=new TreeSet<>();
        for(LLResultTypes.FiducialResult tag:tags){
            if(tag==null)continue;
            int id=tag.getFiducialId();visible.add(id);
            int k=id-first;
            if(k<0 || k>=8)continue; // never aim at the opposing alliance
            double a=tag.getTargetXDegrees(),b=tag.getTargetYDegrees();
            if(Double.isFinite(a) && Double.isFinite(b) && Math.abs(a)<80 && Math.abs(b)<80){
                tx[k/4][k%4]=a;ty[k/4][k%4]=b;
            }
        }
        llVisibleTags=visible.isEmpty()?"NONE":visible.toString();
        HiveAim near=llClusterAim(expected,tx[(expected-first)/4],ty[(expected-first)/4]);
        int other=first+4-(expected-first);
        HiveAim far=llClusterAim(other,tx[(other-first)/4],ty[(other-first)/4]);
        HiveAim aim=near!=null?near:far;
        // The raised CELL is the higher image cluster. Prefer the intended
        // strip when their heights are close; do not combine separate strips.
        if(near!=null && far!=null && far.ty>near.ty+LL_UPPER_MARGIN_DEG)aim=far;
        if(aim==null){llDetectionStatus="NO MATCHING ALLIANCE TAG";return null;}
        llDetectionStatus=(aim.group==expected?"EXPECTED":"ALTERNATE")+" HIVE STRIP - "+
                (aim.count>=2?"CLUSTER":"SINGLE TAG (ESTIMATED CENTER)");
        return aim;
    }

    HiveAim llClusterAim(int base,double[] tx,double[] ty){
        int a=-1,b=-1;
        double best=-1;
        // Pick the widest pair that brackets the center; if partly occluded
        // use any geometrically consistent pair. Reject impossible tag order.
        for(int i=0;i<4;i++)for(int j=i+1;j<4;j++){
            if(!Double.isFinite(tx[i]) || !Double.isFinite(tx[j]))continue;
            if(tx[j]<=tx[i] || Math.abs(ty[i]-ty[j])>12)continue;
            double span=LL_CLUSTER_OFFSETS[j]-LL_CLUSTER_OFFSETS[i];
            double score=span+(LL_CLUSTER_OFFSETS[i]<0 && LL_CLUSTER_OFFSETS[j]>0?20:0);
            if(score>best){best=score;a=i;b=j;}
        }
        if(a<0){
            // Estimate the center from an individual marker, using the
            // measured camera height/pitch and nominal upper CELL height.
            // The offset is approximate; prefer the inner two tags.
            for(int i:new int[]{1,2,0,3}){
                if(!Double.isFinite(tx[i]))continue;
                double pitch=Math.toRadians(LL_PITCH_UP_DEG);
                double factor=Math.sin(pitch)+Math.cos(pitch)*Math.tan(Math.toRadians(ty[i]));
                double z=(LL_TAG_HEIGHT_IN-LL_CAMERA_HEIGHT_IN)/factor;
                double px=Math.tan(Math.toRadians(tx[i]));
                if(Double.isFinite(z) && z>15 && z<180)
                    px-=LL_CLUSTER_OFFSETS[i]/z;
                return new HiveAim(Math.toDegrees(Math.atan(px)),ty[i],String.valueOf(base+i),base,1);
            }
            return null;
        }
        double f=-LL_CLUSTER_OFFSETS[a]/(LL_CLUSTER_OFFSETS[b]-LL_CLUSTER_OFFSETS[a]);
        double px=Math.tan(Math.toRadians(tx[a]))*(1-f)+Math.tan(Math.toRadians(tx[b]))*f;
        double py=Math.tan(Math.toRadians(ty[a]))*(1-f)+Math.tan(Math.toRadians(ty[b]))*f;
        return new HiveAim(Math.toDegrees(Math.atan(px)),Math.toDegrees(Math.atan(py)),
                (base+a)+" / "+(base+b),base,2);
    }

    double hiveDistance(double ty){
        double angle=LL_PITCH_UP_DEG+ty;
        return angle>0 && angle<89?
                (LL_TAG_HEIGHT_IN-LL_CAMERA_HEIGHT_IN)/Math.tan(Math.toRadians(angle)):Double.NaN;
    }

    void reportHiveAim(HiveAim aim){
        if(aim!=null){
            llLastTx=aim.tx;llLastTy=aim.ty;llLastDistance=hiveDistance(aim.ty);llLastTags=aim.tags;llLastGroup=aim.group;
        }else{
            llLastTx=llLastTy=llLastDistance=Double.NaN;llLastTags="NONE";llLastGroup=-1;
        }
        telemetry.addData("LL detection",llDetectionStatus);
        telemetry.addData("LL all visible IDs",llVisibleTags);
        telemetry.addData("LL tags",llLastTags);
        telemetry.addData("LL selected strip",llLastGroup<0?"NONE":llLastGroup+"-"+(llLastGroup+3));
        telemetry.addData("LL frame age (ms)",llFrameAgeMs);
        telemetry.addData("LL tx / ty","%.2f / %.2f",llLastTx,llLastTy);
        telemetry.addData("LL estimated lens distance (in)","%.1f",llLastDistance);
    }

    // Limelight is now an aiming assist, not a prerequisite to scoring.
    // If the tag is missing, stale, or cannot be reached in time, return
    // to the original verified coordinate/IMU heading before feeding.
    // Never launch from an unsafe pose or while the robot is moving.
    boolean alignHive(boolean first){
        state=first?"FIRST LAUNCH - LIMELIGHT AIM":"SECOND LAUNCH - LIMELIGHT AIM";
        robot.stopDrive();robot.setFeeder(0);robot.setIntake(0);
        updatePose();
        if(!active())return false;
        // Clear the previous launch's observation; do not report a stale
        // INIT or first-launch detection as a later aiming decision.
        llDetectionStatus=limelight==null?"CAMERA UNAVAILABLE":"AIM NOT ATTEMPTED";
        llVisibleTags="NONE";llFrameAgeMs=-1;reportHiveAim(null);
        final double coordinateHeading=returnHeading();
        final double begin=match.seconds();
        final double fallbackDeadline=Math.min(first?29:LL_SECOND_AIM_DEADLINE,
                begin+(first?LL_FIRST_AIM_SEC:LL_SECOND_AIM_SEC));
        final double aimDeadline=Math.max(begin,fallbackDeadline-LL_RESTORE_RESERVE_SEC);
        double settled=-1, lastSeen=begin;
        int lastGroup=-1, lockFrames=0;
        long lastFrameTime=Long.MIN_VALUE;
        boolean locked=false, visualTurnCommanded=false;
        try{
            while(limelight!=null && active() && match.seconds()<aimDeadline){
                updatePose();
                if(!active())return false;
                // Do not introduce a new map prerequisite for the original
                // coordinate launch: if a vision turn cannot be made, leave
                // the base heading alone and use its normal shooting logic.
                if(!fits(side,x,y,h))break;
                HiveAim aim=readHiveAim();
                reportHiveAim(aim);
                if(aim==null){
                    settled=-1;lockFrames=0;robot.stopDrive();
                    telemetry.addLine("LL waiting for alliance HIVE tags");
                    if(match.seconds()-lastSeen>=(lastGroup<0?LL_NO_TAG_WAIT_SEC:LL_LOST_TAG_WAIT_SEC))break;
                }else{
                    lastSeen=match.seconds();
                    // A change of strip invalidates the previous settling period.
                    if(aim.group!=lastGroup){settled=-1;lockFrames=0;lastGroup=aim.group;}
                    // getStaleness is the age of the last delivered frame:
                    // infer its arrival time to avoid treating one result as
                    // several independent confirmations.
                    long frameTime=Math.round(match.seconds()*1000)-llFrameAgeMs;
                    boolean newFrame=lastFrameTime==Long.MIN_VALUE || frameTime>lastFrameTime+4;
                    if(newFrame)lastFrameTime=frameTime;
                    double error=aim.tx-LL_AIM_OFFSET_DEG;
                    if(Math.abs(error)<=LL_AIM_TOL_DEG){
                        robot.stopDrive();
                        if(Math.abs(omega)<7 && Math.abs(velocity)<2){
                            if(settled<0){settled=match.seconds();lockFrames=0;}
                            if(newFrame)lockFrames++;
                            if(lockFrames>=3 && match.seconds()-settled>=LL_STABLE_SEC){locked=true;break;}
                        }else {settled=-1;lockFrames=0;}
                    }else{
                        settled=-1;lockFrames=0;
                        // Brake before overshoot rather than holding the
                        // minimum motor power while already turning toward target.
                        double stopping=Math.abs(omega)*LATENCY+omega*omega/(2*TURN_DECEL);
                        if(omega*error<0 && stopping>=Math.abs(error)){
                            robot.stopDrive();report(launchX,launchY);sleep(20);continue;
                        }
                        double power=Math.copySign(Math.max(.14,Math.min(.25,Math.abs(error)*.026)),error);
                        // Never send an unrestricted aim-test turn. If the
                        // map cannot accept steering, use the base heading.
                        if(drive(0,LL_TURN_SIGN*power))visualTurnCommanded=true;
                        else if(!active())return false;
                        else break;
                    }
                }
                report(launchX,launchY);sleep(20);
            }
        }finally{robot.stopDrive();updatePose();}
        if(!active())return false;
        if(locked && fits(side,x,y,h) && Math.abs(omega)<8 && Math.abs(velocity)<2){
            llLaunchMode="LIMELIGHT ALIGNED";
        }else{
            state=first?"FIRST LAUNCH - COORDINATE FALLBACK":"SECOND LAUNCH - COORDINATE FALLBACK";
            if(visualTurnCommanded){
                // Only restore when Limelight actually commanded a turn.
                // Never shoot from an unsafe or unverified changed heading.
                if(!fits(side,x,y,h))return fail("Vision turn outside field limits");
                if(Math.abs(wrap(coordinateHeading-returnHeading()))>2 || Math.abs(omega)>=8){
                    returnTurnBounded(coordinateHeading,2.0,fallbackDeadline);
                }
                robot.stopDrive();updatePose();
                while(active() && match.seconds()<fallbackDeadline &&
                        (Math.abs(omega)>=8 || Math.abs(velocity)>=2)){
                    robot.stopDrive();sleep(15);updatePose();
                }
                if(!active() || !fits(side,x,y,h) ||
                        Math.abs(wrap(coordinateHeading-returnHeading()))>RETURN_BEST_EFFORT_DEG ||
                        Math.abs(omega)>=8 || Math.abs(velocity)>=2)
                    return fail("Cannot safely restore coordinate shooting pose");
            }
            // If no vision steering was sent, nothing changed: continue
            // with precisely the existing V16 coordinate launch routine.
            llLaunchMode="COORDINATE/IMU FALLBACK - NO RELIABLE LL LOCK";
        }
        String detail=llDetectionStatus+" | visible IDs "+llVisibleTags;
        if(first){llFirstMode=llLaunchMode;llFirstDetail=detail;}
        else {llSecondMode=llLaunchMode;llSecondDetail=detail;}
        telemetry.addData("Launch aiming mode",llLaunchMode);
        telemetry.update();
        // A completed aiming decision remains valid for this stationary
        // launch. A tag disappearing while the flywheel spins up (or CELL
        // tips) must not stop feeding. RPM gating remains in launchPreloads.
        return true;
    }

    @Override public void runOpMode(){robot.init(hardwareMap);robot.stopAll();try{
        alliance=selectedAlliance();
        sensor=hardwareMap.get(RevColorSensorV3.class,"pollenSensor");
        try {
            limelight=hardwareMap.get(Limelight3A.class,"limelight");
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(0);
            limelight.start();
        }catch(RuntimeException ex){
            llInitError=String.valueOf(ex.getMessage());
            if(limelight!=null){
                try{limelight.stop();}catch(RuntimeException ignored){}
            }
            limelight=null;
        }
        // Start camera during INIT; camera failure does not prevent coordinate navigation.
        try {vision=new Vision();portal=new VisionPortal.Builder()
            .setCamera(hardwareMap.get(WebcamName.class,"Webcam 1"))
            .setCameraResolution(new Size(640,480)).addProcessor(vision).build();
            telemetry.addLine("Camera initialized; check live preview.");
        }catch(RuntimeException ex){telemetry.addData("Camera unavailable",ex.getMessage());}
        telemetry.addData("Alliance",alliance==0?"RED":"BLUE");
        while(!isStarted()&&!isStopRequested()){
            if(gamepad1.dpad_up)top=true;
            if(gamepad1.dpad_down)top=false;
            // X coordinate of CENTER of robot measured from field center.
            // Left/right change field X by one inch per press. Default is
            // unchanged; only adjust if the actual start is different.
            double initSide=alliance==0?-1:1;
            if(gamepad1.dpad_left&&!lastStartLeft)
                selectedStartAbsX=Math.max(START_X,Math.min(WALL-LENGTH/2-1,selectedStartAbsX-initSide));
            if(gamepad1.dpad_right&&!lastStartRight)
                selectedStartAbsX=Math.max(START_X,Math.min(WALL-LENGTH/2-1,selectedStartAbsX+initSide));
            lastStartLeft=gamepad1.dpad_left;lastStartRight=gamepad1.dpad_right;
            if(gamepad1.x)park=true;
            if(gamepad1.b)park=false;
            telemetry.addData("Program",LL_BUILD);
            telemetry.addData("Limelight",limelight==null?"UNAVAILABLE: "+llInitError:"Pipeline 0");
            telemetry.addData("LL allowed HIVE tag IDs",alliance==0?"30-37":"38-45");
            telemetry.addData("LL expected strip",llGroupStart()+"-"+(llGroupStart()+3));
            telemetry.addLine("Automatic HIVE selection; no tag selection required.");
            reportHiveAim(readHiveAim());
            telemetry.addData("Alliance",alliance==0?"RED":"BLUE");
            telemetry.addData("D-pad up/down",top?"TOP":"BOTTOM");
            telemetry.addData("Start center X/Y (in)","%.2f / %.2f",(alliance==0?-1:1)*selectedStartAbsX,(top?1:-1)*(WALL-LENGTH/2));
            telemetry.addLine("D-pad left/right: adjust starting X ONLY if physically measured.");
            telemetry.addData("X early park / B full auto",park?"PARK AFTER COLLECTION (LEGACY)":"RETURN, SECOND LAUNCH, THEN PARK (DEFAULT)");
            telemetry.update();sleep(20);
        }
        if(isStopRequested())return;
        match=new ElapsedTime();
        robot.setLauncherVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
        initPose();
        state="LAUNCH POSITION";
        if(!leaveStartWall())return;
        // Record the actual stationary pose instead of the position at
        // the instant reverse power was removed.
        if(!navSettle(Math.min(29,match.seconds()+.60))){
            fail("Initial wall clearance did not settle");return;
        }
        updatePose();
        if(Math.abs(selectedStartAbsX-START_X)>.01 &&
                !navigateTo(side*START_X,wallSide*NAV_LAUNCH_Y,startH,Math.min(8.5,match.seconds()+Math.max(5.5,Math.abs(selectedStartAbsX-START_X)/TOP_SPEED+4.8)),"LAUNCH - DYNAMIC APPROACH")){
            fail("Cannot navigate from selected start to shooting coordinate");return;
        }
        updatePose();launchX=x;launchY=y;launchH=h;launchPoseSaved=true;
        if(!alignHive(true)){state="STOPPED - FIRST SHOOTING POSE UNSAFE";return;}
        state="FIRST LAUNCH";
        if(!launchPreloads(sensor,DEFAULT_THRESHOLD_CM,true))
            failure="First launch not confirmed; continuing if time remains";
        if(!active())return;
        updatePose();
        boolean gardenReady=gardenTransitAngled();
        if(!active())return;
        boolean full=false;
        if(gardenReady){
            state="COLLECT THREE";
            full=collectAngled();
        }else{
            // A missed garden waypoint must not end the entire OpMode.
            // Preserve map safety: continue to return only from a legal pose.
            robot.stopDrive();robot.setIntake(0);updatePose();
            if(!active() || !fits(side,x,y,h)){
                fail("Garden entry pose unsafe for continued navigation");return;
            }
            mapWarning=gardenExitReason;
        }
        if(!active())return;
        if(!full)mapWarning="Returning with "+count+" counted; "+gardenExitReason;
        robot.setIntake(0);
        state="RETURN - TRANSIT CLEAR ROW";
        if(park){
            if(parkRobot())state="DONE - PARK TARGET";
            return;
        }
        // Intake and feeder remain OFF on the return. Spin up the flywheel
        // now so the stationary second launch can start without a long wait.
        robot.setFeeder(0);
        robot.setLauncherVelocity(TARGET_RPM*TICKS_PER_REV/60.0);
        if(!finishAtShootingPose())return;
        // Save the return error before parking changes the final field pose.
        savedReturnError=Math.hypot(x-launchX,y-launchY);
        savedReturnHeadingError=wrap(h-startH);
        if(!alignHive(false)){state="STOPPED - SECOND SHOOTING POSE UNSAFE";return;}
        state="SECOND LAUNCH";
        boolean launched=launchPreloads(sensor,DEFAULT_THRESHOLD_CM,false);
        state=launched?"DONE - SECOND LAUNCH":
                (lastLaunchActiveFeedSeconds>=.20?"SECOND FEED EXECUTED - COUNT UNVERIFIED":
                        "STOPPED - SECOND LAUNCH UNCONFIRMED");
        secondLaunchOutcome=state;
        report(launchX,launchY);
        // This is deliberately AFTER the unmodified, blocking launch routine.
        // Unconfirmed count does not block a parking attempt after it exits.
        parkAfterSecondLaunch();
    }finally{robot.stopAll();if(limelight!=null){try{limelight.stop();}catch(RuntimeException ignored){}}if(portal!=null)portal.close();if(vision!=null)vision.release();telemetry.addData("Final state",state);telemetry.addData("Garden result",gardenExitReason);telemetry.addData("Garden entry / collection end (s)","%.2f / %.2f",gardenEntryEndSec,gardenCollectionEndSec);telemetry.addData("First launch aiming",llFirstMode);telemetry.addData("Second launch aiming",llSecondMode);telemetry.addData("First LL observation",llFirstDetail);telemetry.addData("Second LL observation",llSecondDetail);telemetry.addData("Latest LL status",llDetectionStatus);telemetry.addData("Latest LL visible IDs",llVisibleTags);telemetry.addData("Map warning",mapWarning);telemetry.addData("Result",failure.isEmpty()?(state.startsWith("DONE")?"Scoring completed; see parking status":"See final state"):failure);telemetry.addData("Count",count);if(launchPoseSaved){telemetry.addData("Saved shooting pose","%.2f %.2f %.1f",launchX,launchY,wrap(-90-launchH));telemetry.addData("Return error inches","%.2f",Double.isFinite(savedReturnError)?savedReturnError:Math.hypot(x-launchX,y-launchY));}else{telemetry.addData("Saved shooting pose","NOT REACHED");telemetry.addData("Return error inches","N/A");}telemetry.addData("Start heading error at return", "%.2f",Double.isFinite(savedReturnHeadingError)?savedReturnHeadingError:wrap(h-startH));telemetry.addData("Second launch result",secondLaunchOutcome);telemetry.addData("Post-launch parking",postLaunchParkOutcome);telemetry.addData("Final pose","%.2f %.2f %.1f",x,y,wrap(-90-h));reportNavigation();telemetry.update();
        // Keep the failure visible until STOP or the autonomous deadline. Motors are off.
        while(match!=null && opModeIsActive() && match.seconds()<29){idle();sleep(50);}}}
    // V16: retain V15 field coordinates and V42's return-to-saved-pose
    // principle. Reserve the last 4.5 seconds for stationary launching.
    // Stop chasing tiny odometry/IMU deviations once aligned.
    static final double FINAL_POSITION_TOL = 1.25;
    static final double FINAL_APPROACH_TOL = .95;
    static final double FINAL_HEADING_TOL = 2.0;
    static final double TRANSIT_HEADING_TOL = 1.5;

    double returnHeading(){
        return wrap(startH + YAW_SIGN*wrap(lastYaw-startYaw));
    }

    boolean returnSweepFits(double px,double py,double from,double to){
        double delta=wrap(to-from);
        int steps=Math.max(1,(int)Math.ceil(Math.abs(delta)));
        for(int i=0;i<=steps;i++)
            if(!fits(side,px,py,from+delta*i/steps))return false;
        return true;
    }

    boolean returnLineFits(double tx,double ty,double heading){
        double d=Math.hypot(tx-x,ty-y);
        int steps=Math.max(1,(int)Math.ceil(d*4));
        for(int i=0;i<=steps;i++){
            double f=(double)i/steps;
            if(!fits(side,x+(tx-x)*f,y+(ty-y)*f,heading))return false;
        }
        return true;
    }

    // Bounded, low-speed local drive for the final approach. Unlike drive(),
    // a blocked correction does NOT invalidate the pose or abort autonomous.
    boolean returnLocalDrive(double p,double steer){
        if(!active()||!Double.isFinite(p)||!Double.isFinite(steer)){
            robot.stopDrive();return false;
        }
        // Check the local footprint; slow a command near an actual boundary.
        // Do not use the transit controller's full predicted braking arc.
        for(double k=1;k>=.20;k*=.7){
            double d=p*k*TOP_SPEED*.075;
            double a=steer*k*TURN_RATE/TURN_COMMAND_SIGN*.075;
            double px=x,py=y,heading=returnHeading();
            boolean legal=fits(side,px,py,heading);
            for(int j=1;j<=6 && legal;j++){
                double mid=Math.toRadians(heading+a*(j-.5)/6);
                px+=d*Math.cos(mid)/6;py+=d*Math.sin(mid)/6;
                legal=fits(side,px,py,heading+a*j/6);
            }
            if(legal){
                robot.arcadeDrive(p*k,steer*k);
                return true;
            }
        }
        robot.stopDrive();
        mapWarning="Final approach: retrying blocked correction";
        return false;
    }

    // V16: a direct straight return when it fits, otherwise one intermediate
    // turning point selected from the field coordinates. No loop that sends
    // the chassis back to the same clearance waypoint over and over.
    static final double RETURN_DRIVE_END=23.5, RETURN_ALIGN_END=24.5;
    static final double RETURN_BEST_EFFORT_IN=3.0, RETURN_BEST_EFFORT_DEG=4.0;

    static final class ReturnLeg {
        final double tx,ty,heading,distance,score;
        final boolean reverse;
        ReturnLeg(double a,double b,double h,boolean r,double d,double score){
            tx=a;ty=b;heading=h;reverse=r;distance=d;this.score=score;
        }
    }

    boolean returnSegmentFits(double px,double py,double tx,double ty,double heading){
        double d=Math.hypot(tx-px,ty-py);
        int steps=Math.max(1,(int)Math.ceil(d*2));
        for(int i=0;i<=steps;i++){
            double t=(double)i/steps;
            if(!fits(side,px+(tx-px)*t,py+(ty-py)*t,heading))return false;
        }
        return true;
    }

    ReturnLeg planLeg(double px,double py,double ph,double tx,double ty,
                      boolean reverse,boolean terminal){
        double d=Math.hypot(tx-px,ty-py);
        double bearing=d<.05?ph:Math.toDegrees(Math.atan2(ty-py,tx-px));
        double heading=d<.05?ph:wrap(bearing+(reverse?180:0));
        // Leave a margin at the narrow shooting tile. Nominal stage
        // selection uses a tighter 12-degree limit; the measured final leg
        // can accept up to 18 degrees when the actual footprint fits.
        if(terminal && d>FINAL_APPROACH_TOL && Math.abs(wrap(heading-startH))>18)return null;
        if(!returnSweepFits(px,py,ph,heading) ||
           !returnSegmentFits(px,py,tx,ty,heading) ||
           (terminal && !returnSweepFits(tx,ty,heading,startH)))return null;
        double score=d+.075*Math.abs(wrap(heading-ph));
        if(terminal)score+=.095*Math.abs(wrap(startH-heading));
        return new ReturnLeg(tx,ty,heading,reverse,d,score);
    }

    ReturnLeg bestLeg(double px,double py,double ph,double tx,double ty,boolean terminal){
        ReturnLeg a=planLeg(px,py,ph,tx,ty,false,terminal);
        ReturnLeg b=planLeg(px,py,ph,tx,ty,true,terminal);
        if(a==null)return b;
        if(b==null)return a;
        return a.score<=b.score?a:b;
    }

    List<ReturnLeg> planShootingReturn(){
        double ph=returnHeading(),distance=Math.hypot(launchX-x,launchY-y);
        // If already at the target, just do the final heading correction.
        if(distance<=FINAL_APPROACH_TOL && returnSweepFits(x,y,ph,startH))
            return Collections.emptyList();
        ReturnLeg direct=bestLeg(x,y,ph,launchX,launchY,true);
        if(direct!=null)return Collections.singletonList(direct);
        List<ReturnLeg> best=null;double bestScore=Double.POSITIVE_INFINITY;
        // Stage inside the alliance half with enough turning room. The last
        // short leg must arrive almost aligned with the saved shooting pose.
        // Search only geometric candidates, not physical trial-and-error.
        double[] xs={15.0,15.5,16.5,18,20,23,27,32,38,43};
        double[] ys={36,39,41,43,45,47,49,51,53,55,56.5};
        for(double xx:xs)for(double yy:ys){
            double sx=side*xx,sy=wallSide*yy;
            if(Math.hypot(sx-x,sy-y)<2 || Math.hypot(sx-launchX,sy-launchY)<2)continue;
            for(boolean reverse:new boolean[]{true,false}){
                ReturnLeg first=planLeg(x,y,ph,sx,sy,reverse,false);
                if(first==null)continue;
                ReturnLeg last=bestLeg(sx,sy,first.heading,launchX,launchY,true);
                if(last==null || Math.abs(wrap(last.heading-startH))>12)continue;
                double score=first.score+last.score+2;
                if(score<bestScore){bestScore=score;best=Arrays.asList(first,last);}
            }
        }
        return best;
    }

    // If the robot finished at the scoop lane, initially retreat in one
    // direction toward the launch area while creating turning clearance.
    // Stop as soon as a straight route is available.
    List<ReturnLeg> acquireReturnLine(double deadline){
        List<ReturnLeg> route=planShootingReturn();
        if(route!=null)return route;
        if(side!=wallSide && bestLeg(x,y,returnHeading(),side*LANE_X,wallSide*41,false)!=null)
            return null; // use the corridor immediately; no extra clearance travel
        ElapsedTime t=new ElapsedTime();
        double rowHeading=side<0?180:0,dir=Math.cos(Math.toRadians(rowHeading));
        double targetY=side*56.5,nextPlan=0;
        try{
            while(active() && match.seconds()<deadline && t.seconds()<2.0){
                updatePose();
                if(!active() || side*x<=16.0)break;
                if(t.seconds()>=nextPlan){
                    route=planShootingReturn();
                    if(route!=null)break;
                    // On the cross-field route, stop retreating as soon as
                    // the outer corridor is reachable. Staying outboard is
                    // necessary to pass the central keep-out.
                    if(side!=wallSide &&
                            bestLeg(x,y,returnHeading(),side*LANE_X,wallSide*41,false)!=null)break;
                    nextPlan=t.seconds()+.16;
                }
                // Start small near the wall and increase the inward angle
                // only as the chassis actually gains clearance.
                double space=Math.min(Math.min(WALL-Math.abs(x),WALL-Math.abs(y)),
                        side*x-CENTER_BUFFER)-.18;
                double ratio=space/(Math.hypot(WIDTH,LENGTH)/2);
                double limit=ratio>=1?35:Math.max(0,Math.toDegrees(Math.asin(Math.max(0,ratio)))-45);
                double wanted=clip((targetY-y)*dir*(-1)*8.0,Math.min(30,limit));
                double aim=wrap(rowHeading+wanted),err=wrap(aim-returnHeading());
                state="RETURN - SINGLE CLEARANCE REVERSE";
                drive(-.70,TURN_COMMAND_SIGN*clip(err*.032,.25));
                report(launchX,launchY);sleep(15);
            }
        }finally{robot.stopDrive();updatePose();}
        // Recompute after the actual stop rather than using a moving pose.
        return active()?planShootingReturn():null;
    }

    boolean returnTurnBounded(double target,double tolerance,double deadline){
        ElapsedTime timer=new ElapsedTime();
        double settled=-1;
        try{
            while(active() && match.seconds()<deadline && timer.seconds()<1.75){
                updatePose();
                double heading=returnHeading(),error=wrap(target-heading);
                telemetry.addData("Final IMU target / actual","%.1f / %.1f",target,heading);
                telemetry.addData("Final IMU error","%.2f",error);
                if(Math.abs(error)<=tolerance){
                    robot.stopDrive();
                    if(Math.abs(omega)<7){
                        if(settled<0)settled=timer.seconds();
                        if(timer.seconds()-settled>=.075)return true;
                    }else settled=-1;
                }else{
                    settled=-1;
                    if(!returnSweepFits(x,y,heading,target))return false;
                    if(omega*error>0 && Math.abs(error)<8 && Math.abs(omega)>17)
                        robot.stopDrive();
                    else {
                        double p=Math.copySign(Math.min(.56,Math.max(.16,Math.abs(error)*.024)),error);
                        if(!returnLocalDrive(0,TURN_COMMAND_SIGN*p))return false;
                    }
                }
                report(launchX,launchY);sleep(12);
            }
        }finally{robot.stopDrive();updatePose();}
        return active() && Math.abs(wrap(target-returnHeading()))<=tolerance && Math.abs(omega)<7;
    }

    // One heading acquisition, then a straight encoder/IMU translation.
    // Cross-track corrections are small; never rotate to chase the waypoint.
    boolean executeReturnLeg(ReturnLeg leg,boolean terminal){
        if(leg==null || !active() || match.seconds()>=RETURN_DRIVE_END)return false;
        // V42 returnToHome uses a distance-based slowdown, reverse when
        // appropriate, and a two-inch home window. Keep V15's saved field
        // coordinates; aim inside that window before the one final IMU turn.
        double tolerance=terminal?1.35:1.0;
        double maxPower=terminal?.65:.85;
        updatePose();
        if(Math.hypot(leg.tx-x,leg.ty-y)<=tolerance)return true;
        state=terminal?"RETURN - STRAIGHT TO SHOOTING POSE":"RETURN - STRAIGHT LINE";
        if(!returnTurnBounded(leg.heading,2.0,RETURN_DRIVE_END)
                && Math.abs(wrap(leg.heading-returnHeading()))>4.0)return false;
        updatePose();
        double bearing=Math.toRadians(wrap(leg.heading+(leg.reverse?180:0)));
        double ux=Math.cos(bearing),uy=Math.sin(bearing);
        ElapsedTime progress=new ElapsedTime();
        double best=Math.hypot(leg.tx-x,leg.ty-y);
        try{
            while(active() && match.seconds()<RETURN_DRIVE_END){
                updatePose();
                double dx=leg.tx-x,dy=leg.ty-y,dist=Math.hypot(dx,dy);
                double remain=dx*ux+dy*uy,cross=dy*ux-dx*uy;
                telemetry.addData("Straight return distance","%.2f",dist);
                telemetry.addData("Home X / Y inches","%.2f / %.2f",x-launchX,y-launchY);
                telemetry.addData("Straight return heading","%.1f",leg.heading);
                if(dist<=tolerance || (remain<=.35 && Math.abs(cross)<=tolerance+0.35)){
                    robot.stopDrive();
                    if(Math.abs(velocity)<1.5 && Math.abs(omega)<7)return true;
                }else{
                    if(remain<-.45)return false;
                    if(dist<best-.10){best=dist;progress.reset();}
                    double aim=wrap(leg.heading+clip(cross*4.0,7.0));
                    double error=wrap(aim-returnHeading());
                    double limit=speedLimit(Math.max(0,remain),DECEL);
                    double p=Math.max(.16,Math.min(maxPower,Math.min(limit/TOP_SPEED,dist*.055)));
                    if(Math.abs(error)>12)p=Math.min(p,.32);
                    if(Math.abs(velocity)>limit+1 && velocity*(leg.reverse?-1:1)>0)
                        robot.stopDrive();
                    else {
                        // Keep the normal map/braking checks in fast transit.
                        // At low speed use the existing local footprint check.
                        double steer=TURN_COMMAND_SIGN*clip(error*.030,.20);
                        if(p>.35)drive((leg.reverse?-1:1)*p,steer);
                        else returnLocalDrive((leg.reverse?-1:1)*p,steer);
                    }
                }
                if(progress.seconds()>.9)return false;
                report(leg.tx,leg.ty);sleep(12);
            }
            return false;
        }finally{robot.stopDrive();updatePose();}
    }

    boolean finishAtShootingPose(){
        robot.setIntake(0);robot.setFeeder(0);
        // Replan from actual collection stop, including diagonal or
        // perimeter-adjacent poses; the saved first launch coordinate is
        // always the destination.
        boolean arrived=navigateTo(launchX,launchY,startH,RETURN_DRIVE_END,"RETURN - DYNAMIC");
        updatePose();
        if(active()&&Math.hypot(launchX-x,launchY-y)<=RETURN_BEST_EFFORT_IN &&
                Math.abs(wrap(startH-returnHeading()))>FINAL_HEADING_TOL)
            returnTurnBounded(startH,FINAL_HEADING_TOL,RETURN_ALIGN_END);
        robot.stopDrive();updatePose();
        double distance=Math.hypot(launchX-x,launchY-y),error=Math.abs(wrap(startH-returnHeading()));
        telemetry.addData("Return error inches","%.2f",distance);
        telemetry.addData("Return IMU error degrees","%.2f",error);
        report(launchX,launchY);
        if(active()&&distance<=RETURN_BEST_EFFORT_IN&&error<=RETURN_BEST_EFFORT_DEG&&
                Math.abs(velocity)<2&&Math.abs(omega)<8&&fits(side,x,y,h)){
            mapWarning=arrived?"":"Return within bounded launch tolerance";return true;
        }
        return fail("Dynamic return/heading not reached before reserved launch window");
    }

    // R5 dynamic navigation. Every route uses the latest encoder/IMU pose.
    // Candidate points are generated from map clearance and the endpoint
    // headings, not a predetermined sequence of drive/turn instructions.
    static final double NAV_GOAL_TOL=1.25, NAV_HEADING_TOL=2.5;
    static final double NAV_LAUNCH_Y=55.67;
    static final double NAV_CRUISE=.95;
    static final class NavPoint {
        final double x,y;
        NavPoint(double x,double y){this.x=x;this.y=y;}
    }
    static final class NavStep {
        final int node, incoming, key;
        final double heading,cost,priority;
        final ReturnLeg leg;
        final NavStep previous;
        NavStep(int n,int in,int k,double h,double c,double f,ReturnLeg l,NavStep prev){
            node=n;incoming=in;key=k;heading=h;cost=c;priority=f;leg=l;previous=prev;
        }
    }
    static final class NavPlan {
        final List<ReturnLeg> legs;
        final double seconds;
        NavPlan(List<ReturnLeg> legs,double seconds){this.legs=legs;this.seconds=seconds;}
    }
    double navGoalX=Double.NaN,navGoalY=Double.NaN,navGoalHeading=Double.NaN;
    String navRoute="NOT PLANNED",navPhase="INIT";
    int navReplans=0;
    double navEstimatedSeconds=Double.NaN,navCollectionDeadline=Double.NaN;

    // Exact line/expanded rectangular exclusion test: the field and
    // alliance boundaries are convex at a fixed heading, the HIVE is not.
    boolean navSegmentFits(double ax,double ay,double bx,double by,double heading){
        if(!fits(side,ax,ay,heading)||!fits(side,bx,by,heading))return false;
        double e=extent(heading),insideX=HIVE_X+e,insideY=HIVE_Y+e;
        // In one alliance half the forbidden x interval is simply
        // side*x <= insideX. Intersect it with the y interval.
        double sa=side*ax,sb=side*bx;
        if(Math.min(sa,sb)>insideX)return true;
        double enter=0,exit=1;
        if(sa>insideX)enter=(sa-insideX)/(sa-sb);
        if(sb>insideX)exit=(insideX-sa)/(sb-sa);
        double ya=ay+(by-ay)*enter,yb=ay+(by-ay)*exit;
        return Math.min(ya,yb)>insideY || Math.max(ya,yb)<-insideY;
    }
    boolean navTurnFits(double px,double py,double from,double to){
        // The 18x18 square has its maximum projected half-width at
        // 45 + 90*k degrees. Check the two endpoints and any maximum
        // within the shortest sweep, rather than sampling each degree.
        double delta=wrap(to-from),end=from+delta;
        if(!fits(side,px,py,from)||!fits(side,px,py,end))return false;
        double lo=Math.min(from,end),hi=Math.max(from,end);
        double peak=45+90*Math.ceil((lo-45)/90);
        return peak>hi || fits(side,px,py,peak);
    }
    void navAddPoint(List<NavPoint> points,double px,double py,boolean fullTurn){
        if(!Double.isFinite(px)||!Double.isFinite(py))return;
        if(fullTurn){
            if(!fits(side,px,py,45))return;
        }else if(!fits(side,px,py,0))return;
        for(NavPoint p:points)if(Math.hypot(p.x-px,p.y-py)<.35)return;
        points.add(new NavPoint(px,py));
    }
    List<NavPoint> navPoints(double sx,double sy,double sh,double gx,double gy,double gh){
        List<NavPoint> points=new ArrayList<>();
        points.add(new NavPoint(sx,sy));points.add(new NavPoint(gx,gy));
        double radius=extent(45),inner=CENTER_BUFFER+radius+1.0,
                outer=WALL-radius-1.1,aroundX=HIVE_X+radius+1.2,
                aroundY=HIVE_Y+radius+1.2;
        // Angular clearance rays let a chassis next to a wall/centerline
        // reverse straight before turning, or approach the narrow goal
        // along its requested heading.
        for(double step:new double[]{4,8,12,18,25,32}){
            for(int sign:new int[]{-1,1}){
                double ds=step*sign;
                navAddPoint(points,sx+ds*Math.cos(Math.toRadians(sh)),
                        sy+ds*Math.sin(Math.toRadians(sh)),false);
                navAddPoint(points,gx+ds*Math.cos(Math.toRadians(gh)),
                        gy+ds*Math.sin(Math.toRadians(gh)),false);
            }
        }
        // Derive shallow wall-clearance exits from the actual heading
        // and actual available turn angle. This avoids retreating along
        // the wall and then driving back out to the very same place.
        if(!fits(side,sx,sy,45)){
            for(int sign:new int[]{-1,1})for(double offset:new double[]{-8,-5,5,8}){
                double heading=wrap(sh+offset);
                if(!navTurnFits(sx,sy,sh,heading))continue;
                for(double length:new double[]{12,22,32}){
                    double px=sx+sign*length*Math.cos(Math.toRadians(heading));
                    double py=sy+sign*length*Math.sin(Math.toRadians(heading));
                    if(navSegmentFits(sx,sy,px,py,heading))navAddPoint(points,px,py,false);
                }
            }
        }
        // Safe full-turn anchors around the already mapped HIVE envelope.
        for(double xx:new double[]{inner,20,aroundX,LANE_X,outer})
            for(double yy:new double[]{-outer,-41,-aroundY,0,aroundY,41,outer})
                navAddPoint(points,side*xx,yy,true);
        // Align corridor entries with the ACTUAL start and goal coordinates.
        for(double yy:new double[]{sy,gy,Math.copySign(aroundY,sy),Math.copySign(aroundY,gy)}){
            navAddPoint(points,side*aroundX,yy,true);
            navAddPoint(points,side*outer,yy,true);
            navAddPoint(points,side*inner,yy,true);
        }
        return points;
    }
    // Turn cost plus distance and a stop/reacquisition penalty. These are
    // conservative estimates, not timed commands or fixed drive distances.
    double navLegSeconds(double heading,double from,double distance){
        return distance/(TOP_SPEED*.82)+Math.abs(wrap(heading-from))/125.0+.55;
    }
    NavPlan planCoordinateRoute(double sx,double sy,double sh,double gx,double gy,double gh){
        return planCoordinateRoute(sx,sy,sh,gx,gy,gh,true);
    }
    NavPlan planCoordinateRoute(double sx,double sy,double sh,double gx,double gy,double gh,
                                boolean requireFinalHeading){
        if(!Double.isFinite(sx)||!Double.isFinite(sy)||!Double.isFinite(sh)||
                !Double.isFinite(gx)||!Double.isFinite(gy)||!Double.isFinite(gh)||
                !fits(side,sx,sy,sh)||!fits(side,gx,gy,gh))return null;
        if(Math.hypot(gx-sx,gy-sy)<=NAV_GOAL_TOL &&
                (!requireFinalHeading || navTurnFits(sx,sy,sh,gh)))
            return new NavPlan(Collections.<ReturnLeg>emptyList(),
                    requireFinalHeading?Math.abs(wrap(gh-sh))/115.0+.2:.2);
        List<NavPoint> points=navPoints(sx,sy,sh,gx,gy,gh);
        int n=points.size();
        // Incoming node + travel direction identifies a unique heading.
        // Cache straight-line visibility and avoid sampling every edge.
        double[][] edgeHeading=new double[n][n],edgeDistance=new double[n][n];
        byte[][] visible=new byte[n][n];
        double[] best=new double[2*n*n+1];Arrays.fill(best,Double.POSITIVE_INFINITY);
        int rootKey=2*n*n;
        PriorityQueue<NavStep> open=new PriorityQueue<>(Comparator.comparingDouble(p->p.priority));
        NavStep root=new NavStep(0,-1,rootKey,sh,0,Math.hypot(gx-sx,gy-sy)/(TOP_SPEED*.82),null,null);
        best[rootKey]=0;open.add(root);
        int expanded=0;
        while(!open.isEmpty() && expanded<4000){
            NavStep at=open.poll();
            if(at.cost>best[at.key]+1e-8)continue;
            if(at.node==1){
                ArrayList<ReturnLeg> path=new ArrayList<>();
                for(NavStep v=at;v.previous!=null;v=v.previous)path.add(v.leg);
                Collections.reverse(path);
                return new NavPlan(path,at.cost);
            }
            expanded++;
            NavPoint from=points.get(at.node);
            for(int j=1;j<n;j++){
                if(j==at.node)continue;
                NavPoint to=points.get(j);
                if(visible[at.node][j]==0){
                    double d=Math.hypot(to.x-from.x,to.y-from.y);
                    double bearing=Math.toDegrees(Math.atan2(to.y-from.y,to.x-from.x));
                    edgeDistance[at.node][j]=d;edgeHeading[at.node][j]=bearing;
                    visible[at.node][j]=(byte)(d>.20&&navSegmentFits(from.x,from.y,to.x,to.y,bearing)?1:-1);
                }
                if(visible[at.node][j]!=1)continue;
                double d=edgeDistance[at.node][j],bearing=edgeHeading[at.node][j];
                for(int reverse=0;reverse<=1;reverse++){
                    double heading=wrap(bearing+180*reverse);
                    if(!navTurnFits(from.x,from.y,at.heading,heading))continue;
                    if(j==1 && requireFinalHeading && !navTurnFits(gx,gy,heading,gh))continue;
                    double c=at.cost+navLegSeconds(heading,at.heading,d);
                    if(j==1)c+=requireFinalHeading?Math.abs(wrap(gh-heading))/125.0+.20:.20;
                    int key=(at.node*n+j)*2+reverse;
                    if(c>=best[key]-1e-8)continue;
                    best[key]=c;
                    ReturnLeg leg=new ReturnLeg(to.x,to.y,heading,reverse==1,d,c-at.cost);
                    double estimate=c+(j==1?0:Math.hypot(gx-to.x,gy-to.y)/(TOP_SPEED*.82));
                    open.add(new NavStep(j,at.node,key,heading,c,estimate,leg,at));
                }
            }
        }
        return null;
    }

    boolean navSettle(double deadline){
        robot.stopDrive();
        while(active()&&match.seconds()<deadline){
            updatePose();
            if(Math.abs(velocity)<1.5&&Math.abs(omega)<7)return true;
            sleep(12);
        }
        return false;
    }
    boolean navTurn(double target,double deadline){
        double until=Math.min(deadline,match.seconds()+2.1);
        try{
            while(active()&&match.seconds()<until){
                updatePose();double err=wrap(target-returnHeading());
                if(Math.abs(err)<=NAV_HEADING_TOL){
                    if(navSettle(until))
                        return Math.abs(wrap(target-returnHeading()))<=NAV_HEADING_TOL+0.5;
                    return false;
                }
                if(!navTurnFits(x,y,h,target))return false;
                double limit=Math.min(.75,speedLimit(Math.abs(err),TURN_DECEL)/TURN_RATE);
                if(omega*err>0 && Math.abs(omega)>limit*TURN_RATE+5)robot.stopDrive();
                else if(!drive(0,TURN_COMMAND_SIGN*Math.copySign(Math.max(.13,limit),err)) && !active())return false;
                report(navGoalX,navGoalY);sleep(12);
            }
            return false;
        }finally{robot.stopDrive();updatePose();}
    }
    // Follow one mapped segment. Do not chase a bearing through a wall:
    // stop and ask the planner to start again at the measured coordinates.
    boolean executeNavLeg(ReturnLeg leg,double tolerance,double deadline){
        if(leg==null||!active()||match.seconds()>=deadline)return false;
        updatePose();
        if(Math.hypot(leg.tx-x,leg.ty-y)<=tolerance)return navSettle(deadline);
        if(!navTurn(leg.heading,deadline)
                && Math.abs(wrap(leg.heading-returnHeading()))>3.5)return false;
        updatePose();
        if(!navSegmentFits(x,y,leg.tx,leg.ty,leg.heading))return false;
        double bearing=Math.toRadians(wrap(leg.heading+(leg.reverse?180:0)));
        double ux=Math.cos(bearing),uy=Math.sin(bearing);
        double best=Math.hypot(leg.tx-x,leg.ty-y);
        ElapsedTime progress=new ElapsedTime();
        try{
            while(active()&&match.seconds()<deadline){
                updatePose();
                double dx=leg.tx-x,dy=leg.ty-y,dist=Math.hypot(dx,dy);
                double remain=dx*ux+dy*uy,cross=dy*ux-dx*uy;
                telemetry.addData("Nav waypoint / remaining","%.1f, %.1f / %.1f",leg.tx,leg.ty,dist);
                if(dist<=tolerance){
                    if(navSettle(deadline))return Math.hypot(leg.tx-x,leg.ty-y)<=tolerance+.35;
                    return false;
                }
                if(remain<-.50 || Math.abs(cross)>3.0)return false;
                if(dist<best-.10){best=dist;progress.reset();}
                if(progress.seconds()>.90)return false;
                double wanted=wrap(leg.heading+clip(cross*4.0,7.0));
                double err=wrap(wanted-returnHeading());
                double limit=speedLimit(Math.max(0,remain),DECEL);
                double power=Math.max(.16,Math.min(NAV_CRUISE,Math.min(limit/TOP_SPEED,dist*.105)));
                if(Math.abs(err)>12)power=Math.min(power,.30);
                double p=(leg.reverse?-1:1)*power;
                double steer=TURN_COMMAND_SIGN*clip(err*.030,.20);
                if(Math.abs(velocity)>limit+1 && velocity*p>0)robot.stopDrive();
                else if(!drive(p,steer) && !active())return false;
                report(leg.tx,leg.ty);sleep(12);
            }
            return false;
        }finally{robot.stopDrive();updatePose();}
    }
    boolean navigateTo(double gx,double gy,double gh,double deadline,String phase){
        return navigateTo(gx,gy,gh,deadline,phase,true);
    }
    boolean navigateTo(double gx,double gy,double gh,double deadline,String phase,boolean requireFinalHeading){
        navGoalX=gx;navGoalY=gy;navGoalHeading=requireFinalHeading?gh:Double.NaN;navPhase=phase;state=phase;
        robot.stopDrive();
        int blocked=0,executed=0;
        final boolean gardenPhase="GARDEN TRANSIT".equals(phase);
        try{
            while(active()&&match.seconds()<deadline&&executed<(gardenPhase?14:10)){
                updatePose();
                if(!fits(side,x,y,h))return fail("Navigation pose outside mapped field");
                // Garden collection handles the remaining alignment.
                // Avoid an extra precision turn at the narrow perimeter.
                if(gardenPhase && gardenEntryReady(gh)){
                    robot.stopDrive();
                    if(navSettle(Math.min(deadline,match.seconds()+.45)) && gardenEntryReady(gh)){
                        navRoute="GARDEN REGION REACHED";report(gx,gy);return true;
                    }
                }
                double distance=Math.hypot(gx-x,gy-y);
                if(distance<=POST_LAUNCH_PARK_TOL+.35 && !requireFinalHeading){
                    if(navSettle(deadline) && Math.hypot(gx-x,gy-y)<=POST_LAUNCH_PARK_TOL+.35 &&
                            fits(side,x,y,h)){
                        navRoute="ARRIVED - PARK (NO FINAL TURN)";report(gx,gy);return true;
                    }
                    return false;
                }
                if(distance<=NAV_GOAL_TOL && returnSweepFits(x,y,h,gh)){
                    if(navTurn(gh,deadline) && navSettle(deadline)){
                        navRoute="ARRIVED";report(gx,gy);return true;
                    }
                    // Do not keep repeatedly turning at a blocked goal.
                    return false;
                }
                NavPlan path=planCoordinateRoute(x,y,h,gx,gy,gh,requireFinalHeading);
                navReplans++;
                if(path==null||path.legs.isEmpty()){
                    navRoute="NO LEGAL PATH";return false;
                }
                navEstimatedSeconds=path.seconds;
                StringBuilder route=new StringBuilder();
                for(ReturnLeg leg:path.legs){
                    if(route.length()>0)route.append(" -> ");
                    route.append(String.format(Locale.US,"(%.1f, %.1f)%s",leg.tx,leg.ty,leg.reverse?" R":" F"));
                }
                navRoute=route.toString();
                ReturnLeg next=path.legs.get(0);
                double beforeX=x,beforeY=y;
                double finalTolerance=requireFinalHeading?NAV_GOAL_TOL:POST_LAUNCH_PARK_TOL;
                boolean completed=executeNavLeg(next,path.legs.size()==1?finalTolerance:1.0,deadline);
                executed++;
                if(!navSettle(Math.min(deadline,match.seconds()+.30)))return false;
                double progressInches=Math.hypot(x-beforeX,y-beforeY);
                if((completed || gardenPhase) && progressInches>.35)blocked=0;
                else if(++blocked>=(gardenPhase?3:2)){navRoute="STALLED AFTER REPLAN";return false;}
                // Replan at each actual stopped pose (including early stops),
                // instead of executing the remaining old waypoint sequence.
            }
            return false;
        }finally{robot.stopDrive();updatePose();}
    }

    void reportNavigation(){
        telemetry.addData("Nav phase",navPhase);
        telemetry.addData("Nav goal X/Y/heading","%.1f / %.1f / %.1f",navGoalX,navGoalY,navGoalHeading);
        telemetry.addData("Nav route F/R",navRoute);
        telemetry.addData("Nav replans",navReplans);
        telemetry.addData("Nav estimated seconds","%.2f",navEstimatedSeconds);
        telemetry.addData("Nav collection stop time","%.2f",navCollectionDeadline);
    }

    // Re-estimate travel reserve while collecting. The original deadline
    // is still the hard cap; a farther pose can trigger an earlier return.
    double dynamicCollectionLimit(double existingLimit){
        double gx,gy,gh;
        if(park){
            Zone z=alliance==0?RED_ZONE:BLUE_ZONE;
            gx=side*(WALL-extent(45)-1);gy=z.centerY();gh=startH;
        }else {gx=launchX;gy=launchY;gh=startH;}
        NavPlan route=planCoordinateRoute(x,y,h,gx,gy,gh);
        // One failed estimate should allow a short straightening/recovery
        // attempt. Do not treat a transient planner miss as an instant exit.
        if(route==null)return Math.min(existingLimit,match.seconds()+.90);
        double end=park?28.0:RETURN_DRIVE_END;
        double reserve=Math.max(2.5,route.seconds*1.15+1.4);
        return Math.min(existingLimit,end-reserve);
    }

    private boolean launchPreloads(RevColorSensorV3 sensor,double threshold,boolean positionFirst){
        int count=0, entries=0;
        long samples=0;
        double minDistance=Double.POSITIVE_INFINITY,maxDistance=Double.NEGATIVE_INFINITY,sampleRate=0,rpm=0;
        String result="Launch incomplete";
        lastLaunchActiveFeedSeconds=0;
        try {
            robot.stopDrive();
            telemetry.addLine(positionFirst?"First stationary launch":"Second stationary launch");
            telemetry.update();
            robot.setFeeder(0);
            robot.setIntake(0);
            // Spin up during positioning; feeding remains disabled until stopped.
            robot.setLauncherVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
            ElapsedTime positioningTimer = new ElapsedTime();
            // Positioning is handled by the coordinate routine.
            robot.stopDrive();
            if (!active()) return false;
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
            if (spunUp && active()) {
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
            while (active() && (finalClearing
                    ? timer.seconds() < finalSince + exitSec
                    : timer.seconds() < (positionFirst ? TIMEOUT_SEC : 7.0))) {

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
                lastLaunchActiveFeedSeconds=activeFeedSeconds;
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
                    telemetry.addData("Launch aiming mode",llLaunchMode);
                    telemetry.addData("LL last tags",llLastTags);
                    telemetry.addData("LL last tx / ty","%.2f / %.2f",llLastTx,llLastTy);
                    telemetry.addData("LL estimated distance (in)","%.1f",llLastDistance);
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
                    telemetry.addLine("STOP: end autonomous");
                    telemetry.update();
                    display.reset();
                }
                sleep(10);
            }
            if (finalClearing && timer.seconds() >= finalSince + exitSec
                    && active() && !result.equals("Manual abort")) {
                result = "Three passages detected";
            } else if (!finalClearing && timer.seconds() >= (positionFirst ? TIMEOUT_SEC : 7.0)
                    && !result.equals("Manual abort")) {
                result = "Safety timeout";
            }
            boolean success=active() && !result.equals("Manual abort") && finalClearing && timer.seconds()>=finalSince+exitSec && count>=TARGET_COUNT;
            telemetry.addData("Launch result",success?"Three passages; exit clearing completed":result);
            telemetry.addData("Launch passages",count);
            telemetry.addData("Match seconds remaining", "%.1f", 29-match.seconds());
            telemetry.addData("Transition", success ? "READY FOR TURN" : count<TARGET_COUNT ? "COUNT UNVERIFIED" : "BLOCKED: clearing incomplete or match ended");telemetry.update();
            return success;
        } finally {robot.stopAll();robot.retractPusher();}
    }
    private boolean isNear(double cm,double threshold){return Double.isFinite(cm)&&cm>0&&cm<=threshold;}
    private boolean isClear(double cm,double threshold){return cm==Double.POSITIVE_INFINITY||(Double.isFinite(cm)&&cm>=threshold+HYSTERESIS_CM);}
    // V12 garden-only fusion. A blocked sensor is NOT periodically rearmed:
    // a stationary ball or mechanism must never generate repeated counts.
    private static class Passage {
        boolean initialized=false, occupied=false;
        double nearSince=-1, clearSince=-1, occupiedSince=-1;
        boolean update(double cm,double threshold,double now,boolean yellow){
            boolean finite=Double.isFinite(cm) && cm>0;
            boolean near=finite && (cm<=threshold || (yellow && cm<=threshold+2.0));
            boolean clear=cm==Double.POSITIVE_INFINITY || (finite && cm>=threshold+0.5 && !near);
            if(!initialized){
                if(!near && !clear)return false;
                initialized=true;
                // The sensor can already be obstructed before entering the garden.
                // Do not count its first reading as a newly collected ball.
                occupied=near;
                occupiedSince=near?now:-1;
                return false;
            }
            if(occupied){
                clearSince=clear?(clearSince<0?now:clearSince):-1;
                if(clearSince>=0 && now-clearSince>=.06){
                    occupied=false;nearSince=-1;clearSince=-1;occupiedSince=-1;
                }
                return false;
            }
            nearSince=near?(nearSince<0?now:nearSince):-1;
            if(near && now-nearSince>=.035){
                occupied=true;occupiedSince=now;clearSince=-1;return true;
            }
            return false;
        }
    }

    // Track actual pickup approaches rather than counting every yellow object
    // that disappears. Camera-only counts are estimates, not physical proof.
    private static class ScoopTrack {
        final int id;
        final double startX,startY,heading,startBottom,startArea;
        double maxBottom,maxArea,lastBottom,lastSeen,lastX,lastY;
        int observations=0,misses=0;
        ScoopTrack(Ball ball,double now,double x,double y,double h){
            id=ball.id;startX=x;startY=y;heading=h;
            startBottom=ball.r.y+ball.r.height;startArea=ball.area;
            maxBottom=startBottom;maxArea=startArea;
            observe(ball,now,x,y);
        }
        void observe(Ball ball,double now,double x,double y){
            observations++;misses=0;lastSeen=now;lastX=x;lastY=y;
            lastBottom=ball.r.y+ball.r.height;
            maxBottom=Math.max(maxBottom,lastBottom);maxArea=Math.max(maxArea,ball.area);
        }
        double progress(double x,double y){
            double a=Math.toRadians(heading);
            return (x-startX)*Math.cos(a)+(y-startY)*Math.sin(a);
        }
        double afterLastSeen(double x,double y){
            double a=Math.toRadians(heading);
            return (x-lastX)*Math.cos(a)+(y-lastY)*Math.sin(a);
        }
    }

    private static class GardenCounter {
        final Passage passage=new Passage();
        final Map<Integer,ScoopTrack> approaches=new HashMap<>();
        final Set<Integer> countedCameraIds=new HashSet<>();
        // Credits are matched once, so the sensor and camera cannot normally
        // count the same passage twice. Separate nearby camera tracks still
        // each earn their own count if the sensor stays continuously blocked.
        final Deque<Double> sensorCredits=new ArrayDeque<>(),cameraCredits=new ArrayDeque<>();
        int sensorOnly=0,cameraOnly=0,fused=0,lastFrame=0;
        boolean deferAngledCamera=false;
        int deferredCameraId=-1, angledCameraTarget=-1;
        void resetAngledCamera(int locked){
            deferredCameraId=-1;angledCameraTarget=locked;
            approaches.clear();lastFrameTime=-1;
        }
        void commitAngledCamera(double now,Frame f,boolean fresh){
            if(deferredCameraId<0 || !fresh || f==null)return;
            for(Ball b:f.balls)if(b.id==deferredCameraId)return;
            countedCameraIds.add(deferredCameraId);
            record(true,now);
            deferredCameraId=-1;
        }
        double lastFrameTime=-1;
        String lastEvidence="WAITING FOR PICKUP";
        int total(){return Math.min(TARGET_COUNT,sensorOnly+cameraOnly+fused);}
        String sensorState(double now){
            if(!passage.initialized)return "WAITING FOR VALID READING";
            if(!passage.occupied)return "READY";
            return now-passage.occupiedSince>=.45?"BLOCKED - CAMERA BACKUP":"OCCUPIED";
        }
        void expire(Deque<Double> q,double now){
            while(!q.isEmpty() && now-q.peekFirst()>.85)q.removeFirst();
        }
        void record(boolean fromCamera,double now){
            expire(sensorCredits,now);expire(cameraCredits,now);
            Deque<Double> other=fromCamera?sensorCredits:cameraCredits;
            if(!other.isEmpty()){
                other.removeFirst();
                if(fromCamera)sensorOnly--;else cameraOnly--;
                fused++;lastEvidence="SENSOR + CAMERA";
            }else if(total()<TARGET_COUNT){
                if(fromCamera){cameraOnly++;cameraCredits.addLast(now);lastEvidence="CAMERA PICKUP ESTIMATE";}
                else {sensorOnly++;sensorCredits.addLast(now);lastEvidence="SENSOR TRANSITION";}
            }
        }
        void update(double cm,double threshold,double now,boolean yellow,Frame frame,
                    boolean fresh,boolean forward,double x,double y,double h){
            if(passage.update(cm,threshold,now,yellow))record(false,now);
            if(!fresh || !forward){
                // Do not treat a stale image, reverse or pivot as a pickup.
                approaches.clear();lastFrameTime=-1;
                if(frame!=null)lastFrame=frame.number;
                return;
            }
            if(frame.number==lastFrame)return;
            if(lastFrameTime>=0 && now-lastFrameTime>.40)approaches.clear();
            lastFrame=frame.number;lastFrameTime=now;
            Set<Integer> visible=new HashSet<>();
            for(Ball ball:frame.balls){
                visible.add(ball.id);
                if(countedCameraIds.contains(ball.id))continue;
                double bottom=ball.r.y+ball.r.height;
                // Only the central intake corridor; side exits are not pickups.
                boolean corridor=Math.abs(ball.x-CENTER)<=150 && bottom>=300 && ball.area>=260;
                ScoopTrack t=approaches.get(ball.id);
                if(!corridor){approaches.remove(ball.id);continue;}
                if(t!=null && (Math.abs(wrap(h-t.heading))>12 || t.progress(x,y)<-.3)){
                    approaches.remove(ball.id);t=null;
                }
                if(t==null){t=new ScoopTrack(ball,now,x,y,h);approaches.put(ball.id,t);}
                else t.observe(ball,now,x,y);
            }
            Iterator<ScoopTrack> it=approaches.values().iterator();
            while(it.hasNext()){
                ScoopTrack t=it.next();
                if(visible.contains(t.id))continue;
                t.misses++;
                double lost=now-t.lastSeen;
                // Reject occlusions caused by steering, backing up or long camera gaps.
                if(lost>.45 || Math.abs(wrap(h-t.heading))>12 || t.progress(x,y)<-.3){
                    it.remove();continue;
                }
                boolean approached=t.maxBottom-t.startBottom>=8 || t.maxArea>=t.startArea*1.12;
                boolean entered=t.lastBottom>=370 && t.lastBottom>=t.maxBottom-24;
                boolean moved=t.progress(x,y)>=.85 &&
                    (t.afterLastSeen(x,y)>=.15 || t.lastBottom>=410);
                if(t.observations>=2 && t.misses>=2 && lost>=.10 &&
                        approached && entered && moved){
                    if(deferAngledCamera){
                        // Keep at most one candidate per commanded scoop.
                        // Do not publish a count merely because the webcam
                        // lost a ball behind the intake/camera mount.
                        if(deferredCameraId<0 && (angledCameraTarget<0 || t.id==angledCameraTarget))
                            deferredCameraId=t.id;
                    }else{
                        countedCameraIds.add(t.id);
                        record(true,now);
                    }
                    it.remove();
                }
            }
        }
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
