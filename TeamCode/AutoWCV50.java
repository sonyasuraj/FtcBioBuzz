package org.firstinspires.ftc.teamcode;

import android.util.Size;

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

// V50. Slow down late: full approach speed until the brake point, creep
// speed reached 4 in from the A1 (garden) wall. The contact zone (where a
// stop counts as reaching the pollen) stays wide, separately.
// V49. V48 caught 2 of 4. Telemetry: corner at 12.2 s, collection over at
// 25.9 s, the 13 deg sweep was cut off and the 18 deg sweep never ran.
// Each cycle took ~5-6 s, mostly waiting. V49 calls contact as soon as the
// robot has stopped at the row (<1 in/s for 0.3 s), shortens the dwells,
// backs off 5 in, sweeps at 7 in/s and runs garden-only collection to 27.5 s.
// V48. V47 reached the row and took one pollen. Video: the robot sat
// ~4.5 in off the end wall (odometry said ~1.5) and the intake grabs on
// the left/center of the face, so the corner-side pollen sat against the
// frame. V48 follows the first push with angled SWEEP pushes: back off
// 6 in, turn the intake 8 / 13 / 18 deg toward the corner, creep in with
// the intake on. End-wall allowance of CORNER_SIDE_ALLOW_IN covers the
// observed odometry offset; all pushes are at creep speed. The unreliable
// pickup estimate no longer cancels the sweeps.
// V47. Keep driving to the A1 end. In the final creep (square, intake on,
// 5 in/s) the garden-wall map limit is extended by CORNER_OVERTRAVEL_IN so
// odometry error cannot stop the robot short; the real wall/pollen stopping
// the wheels ends the push. The extension applies only to the garden wall,
// only while square, and the exit reverses out under the same allowance.
// V46. From the V43 video: after squaring up the robot crawled ~6 in in
// 6 s. Cause: power was capped at 0.13 whenever heading error exceeded 6
// deg, which is most of the merge. V46 drives the A2 -> A1 run fast
// (~14 in/s), decelerates smoothly to 5 in/s exactly 6 in before the
// pollen, then creeps in with the intake running.
// V45. V44 did not stall; it crawled and timed out. The power step only
// reacted to ZERO progress, so a <1 in/s creep never got more power. V45
// regulates measured speed (approach ~9 in/s, final zone ~5 in/s), adding
// power whenever the robot is slower than that. 'Stuck' now means max
// power and no progress. The push time limit is gone; the match deadline rules.
// V44. V43 still stopped ~5 in short at full push power: most likely side
// drag on the end wall (parts protrude past the 18 in frame). V44 never
// steers toward the end wall in the final zone, targets a wider lane, and
// when stuck backs off 3 in and re-pushes up to 3 more times, each time
// 0.75 in farther from the end wall, intake running throughout.
// V43. Never give up short of the pollen while the robot can still move:
// intake runs the whole push, and when encoders show no progress the drive
// power steps up (0.14 -> 0.26) instead of stopping. Only a stall at full
// push power, the mapped wall, or the deadline ends a push.
// V42. V41 stopped 4-5 in from the pollen: most likely a 5 in back-off
// with only ~2 s left before the 22 s garden-only cutoff, then no time to
// re-push. V42: garden-only corner collection runs to 26.5 s (nothing
// follows it), back-off only with time for a full re-push, light forward
// pressure while the intake dwells at contact, and the last push never
// ends in a back-off.
// V41. Field run of V40 merged cleanly (side 1.77 in, yaw -4.3) and
// physically reached the pollen, but odometry still read 8.3 in to go, so a
// wheel stall at the pollen was treated as a fault. V41 widens the scoop
// zone by CORNER_GAP_SLACK_IN, arrives at scoop speed, treats a stall or
// no-progress anywhere in that zone as contact, dwells longer and re-pushes.
// V40. Field run of V39 reached the corner but stopped 13 in short: the
// merge tilted ~21 deg into the end wall, the leading corner came within
// ~0.6 in, and the map refused every move. V40 merges with a lookahead that
// is limited by a predicted corner clearance, turns 30 in out (longer
// merge), lands on the turn point within 0.5 in, and no longer ends the
// push on a pickup estimate before reaching the pollen.
// V39. Corner transit uses only the fixed-line legs V36 proved on the
// field (4-degree turn tolerance, no 3-inch off-course abort). V38's strict
// waypoint leg crawled through a 1.5-degree turn and never reached the corner.
// V38. Tighter corner lane, gentler final scoop. V37 corner scoop: hug the end wall, face the pollen row square-on and
// push straight in so the 18-inch intake spans all four pollen at once.
// No camera clear-frame gate on the push (V36 stalled waiting for one).
// V36 parallel pass is kept behind CORNER_SCOOP=false.
// Preserve the V21 launcher and field restrictions. Defaults to preload + garden, mirrored BLUE starts on TOP.
// Y requires calibration and an explicit partner plan. A is disabled by
// default. No rear sensor is assumed. Reserve the garden approach with
// your partner before running. Floor colour is not a robot detector.
// Test on blocks, then validate distances, camera timing, braking and
// swept clearances on an isolated practice field before arming C6.
//@Autonomous(name="Auto WC V50 - RED", group="BIOBUZZ")
public class AutoWCV50 extends LinearOpMode {
    // Inches. Internal heading is intake direction, CCW from +X (V1).
    // Driver-facing heading is launcher clockwise from +Y.
    static final double WALL=70.67, WIDTH=18, LENGTH=18, START_X=12.67;
    static final double CENTER_BUFFER=1, ROW=56.5, TURN_X=15.5, LANE_X=48;
    // 6 x 6 tiles from the V16 field model. User located support corners at
    // B/C x boundary and C2/C3 / C4/C5 row boundaries.
    static final double TILE_IN=2*WALL/6.0;
    static final double SUPPORT_CORNER_X=TILE_IN, SUPPORT_CORNER_Y=TILE_IN;
    // PROVISIONAL: measure the outermost support/hive face and bar thickness.
    static final double SUPPORT_OUTER_X=32.5, SUPPORT_END_EXTRA_Y=1.5;
    // The C-side face may protrude into C; replace this example with the
    // measured MINIMUM clear width (centerline to all obstructing surfaces,
    // through the full robot height including launcher and camera).
    static final double C_CLEAR_WIDTH_IN=TILE_IN-.5;
    static final boolean C_CORRIDOR_CALIBRATED=false;
    static final double C_CENTERLINE_MARGIN=2.0;
    static final double PARTNER_MARGIN=3.0;
    // Camera projection examples ONLY. Measure camera center height, forward
    // offset, pitch DOWN, horizontal FOV and actual floor HSV illumination.
    static final boolean VISION_NAV_CALIBRATED=false;
    static final double NAV_CAMERA_HEIGHT_IN=9.0, NAV_CAMERA_FORWARD_IN=6.5;
    static final double NAV_CAMERA_PITCH_DEG=27.0, NAV_CAMERA_HFOV=60.0;
    static final int NAV_FLOOR_MAX_SAT=55, NAV_FLOOR_MIN_VAL=35, NAV_FLOOR_MAX_VAL=215;
    static final double NAV_MAX_AGE_SEC=.35, NAV_MIN_LOOK_IN=12, NAV_MAX_BLIND_IN=16;
    static final double NAV_HALF_SWATH=WIDTH/2+1;
    static final double NAV_MAX_LOOK_IN=48, NAV_SLOW_POWER=.60, NAV_STOP_MARGIN=4;
    static final double NAV_SCAN_SEC=.55;
    enum PartnerPlan {
        UNKNOWN(-1,0), CLEAR_COORDINATED(-1,0),
        A4_RESERVED(0,4), A5_RESERVED(0,5), A6_RESERVED(0,6), C6_RESERVED(2,6),
        A1_GARDEN_RESERVED(0,1), B1_RESERVED(1,1), B2_RESERVED(1,2),
        B3_RESERVED(1,3), B4_RESERVED(1,4), B5_RESERVED(1,5), B6_RESERVED(1,6);
        final int col,row;
        PartnerPlan(int col,int row){this.col=col;this.row=row;}
    }
    // V21 PHASE 5. In the C6 mission the bumpers choose a preference.
    // X still runs V18's separate, early garden-to-parking test.
    enum ParkTile{A5,A4}
    ParkTile preferredPark=ParkTile.A5, selectedPark;
    static final double PARK_END=28.9, PARK_A5_SEC=8.0, PARK_A4_SEC=8.3;
    static final double PARK_SCAN_WAIT=.64, C5_Y=44.5;
    // Red: C5 at (-14.8,44.5). Intake initially points along -Y,
    // then aims toward the best available first leg. Blue mirrors RED.
    double c5X(){return side*C6_X;}
    double c5Y(){return -side*C5_Y;}
    double acrossHeading(){return side<0?180:0;}
    boolean parkingNow=false,shotPoseLost=false;
    String parkStatus="NOT STARTED",secondResult="NOT STARTED";
    double parkFeedCutoff=Double.POSITIVE_INFINITY,parkHeading;
    double driveDeadline(){return parkingNow?PARK_END:RETURN_DRIVE_END;}
    double parkReserve(ParkTile tile){return partnerPlan==PartnerPlan.A4_RESERVED?9.9:tile==ParkTile.A4?PARK_A4_SEC:PARK_A5_SEC;}
    enum RouteMode{STAGE,C_DIRECT,OUTER_AB,PARK}
    PartnerPlan partnerPlan=PartnerPlan.UNKNOWN;
    boolean visionRoute=true,directCorridor=false,mapReady=false;
    double measuredClearWidth=C_CLEAR_WIDTH_IN;
    final List<FieldBox> fieldObstacles=new ArrayList<>();
    String selectedRoute="NONE", visionDecision="NOT SCANNED";
    boolean visionBlocked=false;
    double stageX,stageY,stageH;
    // Provisional tuning values in inches, seconds and degrees.
    static final double TOP_SPEED=40, DECEL=55, LATENCY=.08;
    static final double TURN_RATE=220, TURN_DECEL=650;
    // V21: Y arms the camera-checked C6 test. A arms MAP-ONLY solo test.
    // Required for both modes. This flag alone never starts a C6 mission.
    static final boolean C6_ROUTE_CALIBRATED=false;
    static final boolean ALLOW_MAP_ONLY_TEST=false;
    static final double START_YAW_SLACK_IN=.25;
    boolean leavingWall=false;
    double cornerOvertravel=0; // V47: extra garden-wall allowance during the final square creep
    double cornerSideAllow=0;  // V48: extra end-wall allowance during sweep pushes
    String initNotice="",endgame="Not planned",lastLaunchReason="";
    int secondTarget;
    static final double C_MAX_YAW_DEG=2.0, C_TRACK_IN=.30;
    static final double NO_PASSAGE_SEC=1.2;
    static final double PARK_GUARD_SEC=.55;
    static final double REVERSE_CAP=.30, MAX_EXIT_IN=24;
    boolean exitClearance=false;
    
    // Phase timestamps use the actual match clock, including sensor waits.
    double firstDone=-1,gardenReached=-1,gardenDone=-1,c6Reached=-1,c6Done=-1,parkReached=-1;
    boolean top=false, park=false, c6Armed=false, c6Transit=false;
    // RED C6: opposite end from the default RED/BOTTOM starting position.
    // BLUE uses the 180-degree field mirror. All coordinates are provisional.
    // Shift the shooting center 2.13 inches toward B so the square can
    // turn after firing without crossing the centerline or backing blind.
    // Check launcher aim at this lateral offset on the actual field.
    static final double C6_X=14.8, C6_INTAKE_WALL_GAP=7.0;
    static final double C6_HIVE_MARGIN=2.0, C6_BOUNDARY_MARGIN=.10;
    double secondX, secondY, secondH;
    boolean secondPoseSet=false;
    int lastLaunchCount=0, firstLaunchCount=0, secondLaunchCount=0;
    double side, wallSide, launchX, launchY, launchH, startH, startYaw;
    boolean launchPoseSaved=false;
    double lastLaunchActiveFeedSeconds=0;
    static final double EARLY_PARK_ROW=(23.56+46.56)/2;
    static double extent(double angle){
        double a=Math.toRadians(angle);
        return (WIDTH*Math.abs(Math.sin(a))+LENGTH*Math.abs(Math.cos(a)))/2;
    }
    static final class FieldBox{
        final double minX,maxX,minY,maxY,margin;
        final String name;
        FieldBox(String n,double x0,double x1,double y0,double y1,double m){
            name=n;minX=Math.min(x0,x1);maxX=Math.max(x0,x1);
            minY=Math.min(y0,y1);maxY=Math.max(y0,y1);margin=m;
        }
        boolean contains(double px,double py,double extent){
            double e=extent+margin;
            return px>=minX-e&&px<=maxX+e&&py>=minY-e&&py<=maxY+e;
        }
        boolean intersects(double px,double py,double tx,double ty,double extent){
            double e=extent+margin,enter=0,exit=1;
            double[] a={px,py},d={tx-px,ty-py};
            double[] low={minX-e,minY-e},high={maxX+e,maxY+e};
            for(int i=0;i<2;i++){
                if(Math.abs(d[i])<1e-9){
                    if(a[i]<low[i]||a[i]>high[i])return false;
                }else{
                    double t1=(low[i]-a[i])/d[i],t2=(high[i]-a[i])/d[i];
                    enter=Math.max(enter,Math.min(t1,t2));exit=Math.min(exit,Math.max(t1,t2));
                    if(enter>exit)return false;
                }
            }
            return true;
        }
    }

    // Budget lateral and yaw error together on both sides, even though
    // the actual footprint is also checked on every drive command.
    static double minimumCWidth(){
        return 2*(extent(C_MAX_YAW_DEG)+C_TRACK_IN)
                +C_CENTERLINE_MARGIN+C6_HIVE_MARGIN+C6_BOUNDARY_MARGIN;
    }
    static boolean corridorWidthValid(double width){
        return Double.isFinite(width)&&width>minimumCWidth()
                &&width<=SUPPORT_CORNER_X+.25&&width<SUPPORT_OUTER_X;
    }
    double cLaneCenter(){
        return ((WIDTH/2+C_CENTERLINE_MARGIN+C6_BOUNDARY_MARGIN)+
                (measuredClearWidth-WIDTH/2-C6_HIVE_MARGIN))/2;
    }
    void configureFieldMap(boolean measuredCorridor,double clearWidth){
        fieldObstacles.clear();mapReady=false;measuredClearWidth=clearWidth;
        directCorridor=measuredCorridor&&corridorWidthValid(clearWidth);
        double yBar=SUPPORT_CORNER_Y+SUPPORT_END_EXTRA_Y;
        if(directCorridor){
            // Carve out the measured C corridor ONLY when the full height
            // and both support corners were physically verified. Model the
            // space between bar corners conservatively as occupied.
            for(double sign:new double[]{-1,1})
                fieldObstacles.add(new FieldBox("HIVE + SIDE SUPPORTS",
                    sign*clearWidth,sign*SUPPORT_OUTER_X,-yBar,yBar,C6_HIVE_MARGIN));
        }else{
            fieldObstacles.add(new FieldBox("UNCALIBRATED HIVE + BARS",
                -SUPPORT_OUTER_X,SUPPORT_OUTER_X,-yBar,yBar,C6_HIVE_MARGIN));
        }
        // Partner reservations cover the whole assigned tile, all match.
        // A moving partner must agree to stay out of the selected travel
        // corridor; a reserved parking tile alone is not its moving path.
        if(partnerPlan.col>=0){
            int col=partnerPlan.col,row=partnerPlan.row;
            double absX=(2.5-col)*TILE_IN;
            double redY=-WALL+(row-.5)*TILE_IN;
            double cx=side*absX,cy=-side*redY;
            fieldObstacles.add(new FieldBox("PARTNER RESERVED TILE",
                cx-TILE_IN/2,cx+TILE_IN/2,cy-TILE_IN/2,cy+TILE_IN/2,PARTNER_MARGIN));
        }
        mapReady=true;
    }

    boolean navFits(double px,double py,double heading){
        if(!mapReady||!Double.isFinite(px)||!Double.isFinite(py)||!Double.isFinite(heading))return false;
        double e=extent(heading),b=c6Transit?C6_BOUNDARY_MARGIN:0;
        // Entire chassis, not just center, stays in A/B/C for RED. BLUE
        // mirrors in its own half. Initial wall-touch pose remains allowed.
        double startSlack=leavingWall&&wallSide*py>WALL-LENGTH/2-.4&&
                Math.abs(wrap(heading-wallSide*90))<1.6?START_YAW_SLACK_IN:0;
        if(c6Transit&&directCorridor&&side*px<TILE_IN&&
                Math.abs(py)<=SUPPORT_CORNER_Y+SUPPORT_END_EXTRA_Y+C6_HIVE_MARGIN+e){
            if(Math.abs(side*px-cLaneCenter())>C_TRACK_IN ||
                    Math.abs(wrap(heading-secondH))>C_MAX_YAW_DEG)return false;
        }
        if(side*px-e<CENTER_BUFFER+b-1e-6 ||
            Math.abs(px)+e>WALL-b+(side*px>0?cornerSideAllow:0)+1e-6 ||
            Math.abs(py)+e>WALL-b+startSlack+(side*py>0?cornerOvertravel:0)+1e-6)return false;
        for(FieldBox o:fieldObstacles)if(o.contains(px,py,e))return false;
        return true;
    }
    void setupSecondPose(){
        secondX=side*C6_X;
        secondY=-side*(WALL-LENGTH/2-C6_INTAKE_WALL_GAP);
        secondH=-side*90; // Intake toward opposite wall; launcher toward hive.
        secondPoseSet=true;
        // Garden-side C1/C2 entry turning bay: full 18-inch diagonal clears
        // centerline, wall and support bar row. Stage before scanning.
        stageX=side*14.3;stageY=side*54.5;stageH=-side*90;
    }
    static double speedLimit(double distance,double decel){
        double loss=LATENCY*decel;
        return Math.sqrt(loss*loss+2*decel*Math.max(0,distance))-loss;
    }
    // Phase 3 timing goal is diagnostic. A time overrun never authorizes
    // launching from the wrong pose. Absolute match deadlines still apply.
    static final double TRANSIT_GOAL_SEC=5.0;
    static final boolean SMOOTH_TRANSIT=true;
    // These are power ceilings. Verify TOP_SPEED, DECEL and LATENCY at the
    // selected settings. Lower the ceilings for initial supervised trials.
    static final double STRAIGHT_LIMIT=.90, BEND_LIMIT=.60;
    // End the entry bend and start the exit bend beyond the support zone.
    static final double C_BLEND_END=38.25;
    double transitStart=-1,exitEnd=-1,entryEnd=-1,cruiseEnd=-1;
    boolean smoothCommand=false,continuousApproach=false;
    String exitStyle="standard",crossStyle="standard";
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
        robot.stopDrive();
        if(!valid)return false;
        failure=!opModeIsActive()?"Driver stop":match!=null&&match.seconds()>=29?"Match deadline":reason;
        return false;
    }
    boolean sensorFault(String reason){
        robot.stopAll();failure=reason;valid=false;return false;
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
            if(!navFits(px,py,h+a*i/n))return false;
        }
        return true;
    }
    // Sample the commanded arc during control latency as well as the
    // braking arc. Translation and rotation may slow at different rates.
    boolean commandFits(double v,double w){
        double tx=x,ty=y;
        for(int i=1;i<=8;i++){
            double r=Math.toRadians(h+w*LATENCY*(i-.5)/8);
            tx+=v*LATENCY*Math.cos(r)/8;
            ty+=v*LATENCY*Math.sin(r)/8;
            if(!navFits(tx,ty,h+w*LATENCY*i/8))return false;
        }
        return true;
    }
    boolean drive(double p,double steer){
        if(parkingNow&&match.seconds()>=PARK_END){robot.stopDrive();return false;}
        if(!active())return halt("Drive disabled");
        if(!Double.isFinite(p)||!Double.isFinite(steer)||!Double.isFinite(x)||!Double.isFinite(y)||
                !Double.isFinite(h)||!Double.isFinite(velocity)||!Double.isFinite(omega))
            return sensorFault("Nonfinite pose, velocity or command");
        if(!navFits(x,y,h)){
            robot.stopDrive();mapWarning="Pose outside map - stopped";return false;
        }
        if(leavingWall&&(p>=0||steer!=0))return halt("Start requires straight reverse");
        if(c6Transit&&p<0&&!exitClearance)return halt("Unobserved reverse refused");
        if(p<0&&(exitClearance||!leavingWall))p=Math.max(p,-REVERSE_CAP);
        if(c6Transit&&!visionRoute)p=clip(p,.35);
        if(!clear(velocity,omega)){robot.stopDrive();mapWarning="Braking at boundary";return false;}
        for(double k=1;k>.09;k*=.8){
            double cmdV=p*k*TOP_SPEED,cmdW=steer*k*TURN_RATE/TURN_COMMAND_SIGN;
            if(commandFits(cmdV,cmdW)&&clear(cmdV,cmdW)){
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
    static final int FIRST_TARGET_COUNT=3;
    static final int GARDEN_TARGET_COUNT=4;
    static final int SECOND_TARGET_COUNT=4;
    static final double SECOND_TIMEOUT_SEC=6.0, SECOND_READY_DWELL_SEC=.12;
    static final double C6_COLLECTION_DEADLINE=12.5;
    static final double TIMEOUT_SEC = 4.5;
    static final double FIRST_EXIT_SEC = 0.20; // flywheel only; feeder stops at third passage
    static final double FIRST_INTAKE_PULSE_SEC = 0.40;
    // As in V19, shorten spacing only after a confirmed passage. Unconfirmed
    // intake pulses retain their previous 0.50 s rest.
    static final double FIRST_INTAKE_REST_SEC = 0.50;
    static final double FIRST_CONFIRMED_REST_SEC = 0.22;
    static final double FIRST_CLEAR_SEC = 0.22;
    static final double DEFAULT_THRESHOLD_CM = 5.0;

    static final double FEEDER_LEAD_SEC = 0.20;
    static final double INTAKE_PULSE_SEC = 0.40;
    static final double INTAKE_REST_SEC = 0.20;
    static final double CLEAR_SEC = 0.25;
    static final double FINAL_CLEAR_SEC = 0.50;
    static final double LAUNCH_DEBOUNCE_SEC = 0.025;

    final RobotHardware robot=new RobotHardware();
    // Some team builds have a separate positional pusher. The CRServo
    // version only has stopAll(). Retain the optional public hook.
    void retractIfPresent(){
        //try{robot.getClass().getMethod("retractPusher").invoke(robot);}
        //catch(NoSuchMethodException noPusher){/* CRServo-only build */}
        //catch(ReflectiveOperationException problem){
        //    throw new IllegalStateException("Pusher retraction failed",problem);
        //}
    }
    
    RevColorSensorV3 sensor; ElapsedTime match;
    VisionPortal portal; Vision vision;
    static final double CAMERA_YAW_SIGN=-1, CAMERA_HFOV=60, CAMERA_MAX_ANGLE=12;
    double x,y,h,lastYaw,threshold=6.0; int l,r,count; boolean valid=true;
    String state="INIT", failure="", mapWarning=""; int alliance=0;
    //@Autonomous(name="Auto WC V50 - BLUE", group="BIOBUZZ")
    public static class Blue extends AutoWCV50 {
        @Override protected int selectedAlliance(){return 1;}
    }
    protected int selectedAlliance(){return 0;}
    static double wrap(double a){return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(a)),Math.cos(Math.toRadians(a))));}
    static double clip(double a,double b){return Math.max(-b,Math.min(b,a));}
    // Garden-only practice gets extra retries; keep time for return in Y.
    double collectionDeadline(){return park?17.0:c6Armed?C6_COLLECTION_DEADLINE:CORNER_SCOOP?CORNER_GARDEN_ONLY_DEADLINE:22.0;}
    boolean active(){return opModeIsActive() && match.seconds()<29 && valid;}
    void initPose(){
        side=alliance==0?-1:1;wallSide=top?1:-1;
        x=side*START_X;y=wallSide*(WALL-LENGTH/2);h=wallSide*90;startH=h;
        lastYaw=robot.getHeading();startYaw=lastYaw;l=robot.getLeftTicks();r=robot.getRightTicks();
        lastSample=System.nanoTime();if(!Double.isFinite(lastYaw))sensorFault("Invalid initial IMU yaw");
    }
    void updatePose(){double yaw=robot.getHeading();int nl=robot.getLeftTicks(),nr=robot.getRightTicks();
        double scale=RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION;
        if(!Double.isFinite(yaw)||!Double.isFinite(scale)||scale<=0){sensorFault("Lost IMU or invalid encoder scale");return;}
        double dh=YAW_SIGN*wrap(yaw-lastYaw), d=(LEFT_SIGN*(nl-l)+RIGHT_SIGN*(nr-r))/(2*scale);
        sample(d,dh);double mid=Math.toRadians(h+dh/2);x+=d*Math.cos(mid);y+=d*Math.sin(mid);h=wrap(h+dh);lastYaw=yaw;l=nl;r=nr;
    }
    void report(double tx,double ty){if(gardenReached>=0&&gardenDone<0)showPickup(state);telemetry.addData("State",state);telemetry.addData("Pose X Y heading","%.2f %.2f %.1f",x,y,wrap(-90-h));telemetry.addData("Target","%.2f %.2f",tx,ty);telemetry.addData("Audience wall center distance",y+WALL);telemetry.addData("Garden pickup estimate",count+" / "+GARDEN_TARGET_COUNT);telemetry.addData("Collection deadline (match sec)",collectionDeadline());telemetry.addData("Time left","%.1f",29-match.seconds());telemetry.addData("Failure",failure);telemetry.addData("Map warning",mapWarning);telemetry.addData("Route",selectedRoute);if(parkingNow)telemetry.addData("Park",parkStatus);telemetry.addData("Vision path",visionDecision);if(vision!=null)cameraTimes(vision.frame);telemetry.update();}
    boolean fail(String why){failure=why;return false;}
    boolean turn(double target){return turn(target,1.5);}
    boolean turn(double target,double tolerance){
        ElapsedTime timer=new ElapsedTime();
        // Garden steering can correct a small residual heading error.
        // Preserve the original precision for shooting and other turns.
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
    double legPowerCap=1, fixedArrival=-1;
    boolean leg(double tx,double ty,boolean reverse){
        return leg(tx,ty,reverse,false);
    }
    // The fixed-line mode is used ONLY for outbound garden transit.
    // Never chase the instantaneous bearing to a nearly reached waypoint:
    // keep the precomputed travel heading and make small IMU corrections.
    boolean leg(double tx,double ty,boolean reverse,boolean fixedGardenLine){
        updatePose();
        double dist=Math.hypot(tx-x,ty-y);
        boolean garden=fixedGardenLine;
        double arrival=garden?(fixedArrival>0?fixedArrival:1.25):.55;
        if(dist<=arrival)return active();
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        double target=wrap(bearing+(reverse?180:0));
        // Validate the segment before commanding a turn or translation.
        int steps=(int)Math.ceil(dist*4);
        for(int i=0;i<=steps;i++){
            double t=(double)i/steps;
            if(!navFits(x+(tx-x)*t,y+(ty-y)*t,target))return halt("Invalid route segment");
        }
        if(!returnSweepFits(x,y,h,target))return halt("Waypoint turn has no clearance");
        if(Math.abs(wrap(target-h))>2&&!turn(target,garden?4:1.5))return false;
        double ux=Math.cos(Math.toRadians(bearing)),uy=Math.sin(Math.toRadians(bearing));
        ElapsedTime timer=new ElapsedTime(),progress=new ElapsedTime();
        double best=dist;
        try{
            while(active()&&timer.seconds()<7){
                updatePose();
                double dx=tx-x,dy=ty-y,remain=dx*ux+dy*uy,cross=dy*ux-dx*uy;
                double distance=Math.hypot(dx,dy);
                if(distance<=arrival || (fixedGardenLine && remain<=(fixedArrival>0?fixedArrival*.5:.75))){
                    robot.stopDrive();
                    if(Math.abs(velocity)<2)return true;
                    sleep(12);continue;
                }
                
                if(distance<best-.1){best=distance;progress.reset();}
                if(!garden && (progress.seconds()>1.0 || Math.abs(cross)>3))return halt("Waypoint stalled or off course");
                if(garden && progress.seconds()>.85)return halt("Garden waypoint stalled - retry from measured pose");
                double e=wrap(target+clip(cross*5,12)*Math.signum(remain)-h);
                if(garden && fixedGardenLine){
                    // Cross-track correction is deliberately small; the IMU
                    // keeps the chassis parallel to the planned line.
                    e=wrap(target+clip(cross*3.0,4.0)-h);
                }
                double limit=speedLimit(Math.abs(remain),DECEL);
                double p=Math.copySign(Math.max(.13,Math.min(legPowerCap,limit/TOP_SPEED)),remain)*(reverse?-1:1);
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
        leavingWall=true;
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
        }finally{leavingWall=false;robot.stopDrive();updatePose();}
    }
    boolean routeFits(double tx,double ty){
        updatePose();
        double distance=Math.hypot(tx-x,ty-y);
        if(distance<=.55)return true;
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        double target=wrap(bearing+(Math.abs(wrap(bearing-h))>90?180:0));
        double delta=wrap(target-h);
        int turns=Math.max(1,(int)Math.ceil(Math.abs(delta)));
        for(int i=0;i<=turns;i++)if(!navFits(x,y,h+delta*i/turns))return false;
        int steps=Math.max(1,(int)Math.ceil(distance*4));
        for(int i=0;i<=steps;i++){
            double t=(double)i/steps;
            if(!navFits(x+(tx-x)*t,y+(ty-y)*t,target))return false;
        }
        return true;
    }
    boolean go(double tx,double ty){
        updatePose();
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        return leg(tx,ty,Math.abs(wrap(bearing-h))>90);
    }
    // Approach the start of the side-wall row before turning toward it.
    // Both alliances rotate the field pose by 180 degrees, so the wall
    // remains on the intake's left in the unmirrored camera image.
    // Keep the intake parallel through entry. Aiming at the row starts
    // from a fresh camera observation or the measured handoff position.
    static double approachPower(double error,double limit){
        if(!Double.isFinite(error)||!Double.isFinite(limit)||limit<=0||Math.abs(error)>16)return 0;
        return Math.min(Math.abs(error)>6?.16:.24,limit);
    }
    static double approachSteer(double error){
        if(Math.abs(error)>16)return Math.copySign(.21,error);
        return clip(error*.012,.105);
    }
    static boolean readyForScoopAim(double remaining,boolean closeImage,double range,boolean wall){
        // No early handoff solely because a distant wall is visible.
        return remaining<=.60||closeImage||(Double.isFinite(range)&&range<=(wall?12:9));
    }
    String approachLog="Not in A1";
    int entryCommands=0,entryRefused=0;
    double entryTravel=0;
    static final double GARDEN_TURNING_Y=54.0;
    static final double GARDEN_NEAR_WALL_Y=54.0; // turn with room before the scoop lane
    static final double GARDEN_APPROACH_X=25.0;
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
        state="GARDEN TRANSIT";
        if(side==wallSide){
            // Preserve the shallow clearance move near the centerline. Shorten
            // it only when the whole path and turn fit the existing field map.
            double clearanceY=wallSide*44.0;
            if(!routeFits(side*TURN_X,clearanceY))clearanceY=wallSide*41.0;
            if(!leg(side*TURN_X,clearanceY,true,true))return false;
            updatePose();
            // Go toward the wall on a cardinal, constant-heading leg instead
            // of diagonally hunting the garden waypoint.
            double turnLaneX=x,turnLaneY=side*GARDEN_TURNING_Y;
            if(routeFits(turnLaneX,turnLaneY)){
                if(!gardenLineTo(turnLaneX,turnLaneY))return false;
                // One shallow merge toward the perimeter. At the target the
                // nominal side clearance is 70.67-54-9 = 7.67 inches.
                // If the shallow merge does not fit, keep the wider turning lane.
                double nearX=side*GARDEN_APPROACH_X,nearY=side*GARDEN_NEAR_WALL_Y;
                if(gardenForwardMergeFits(nearX,nearY,rowHeading)){
                    if(!leg(nearX,nearY,false,true))return false;
                }else if(!leg(nearX,side*ROW,false,true))return false;
            }else{
                // Preserve the original safe approach if the measured start
                // pose makes the new cardinal segment geometrically impossible.
                if(!go(side*GARDEN_APPROACH_X,side*GARDEN_TURNING_Y))return false;
            }
        }else{
            // Opposite-wall routes must use the outer corridor around midfield.
            // Keep its tested waypoints; use a stable coordinate line for
            // the final garden entry rather than chasing the target bearing.
            if(!leg(side*TURN_X,wallSide*41,true,true))return false;
            if(!leg(side*LANE_X,wallSide*41,false,true)||
                    !leg(side*LANE_X,side*44,false,true))return false;
            if(!gardenLineTo(side*GARDEN_APPROACH_X,side*GARDEN_TURNING_Y))return false;
        }
        updatePose();
        state="A1 - ENTER PARALLEL";
        if(Math.abs(wrap(rowHeading-h))<=8)return active()&&navFits(x,y,h);
        return returnSweepFits(x,y,h,rowHeading)&&turn(rowHeading,5.0);
    }

    boolean parkRobot(){
        state="PARK";
        double py=-side*EARLY_PARK_ROW;
        if(!leg(side*LANE_X,py,false)||!turn(acrossHeading()))return false;
        // Leave room for the full corner sweep at the final turn.
        if(!leg(side*57.1,py,false))return false;
        return turn(startH);
    }
    // Collection-only geometry. ROW stays at the V6 transit coordinate.
    // Bring the 18-inch chassis closer to perimeter pollen without swinging
    // a corner into the wall. The extra margin allows for encoder/IMU noise.
    static final double GARDEN_ANGLE_MARGIN=.55;
    double gardenLimitHeading(double desired,double rowHeading){
        double space=Math.min(Math.min(WALL-Math.abs(x),WALL-Math.abs(y)),
                              side*x-CENTER_BUFFER)-(exitClearance?.32:GARDEN_ANGLE_MARGIN);
        // On our square chassis, projected half-width is 9*(cos(a)+sin(a)).
        double ratio=space/(Math.hypot(WIDTH,LENGTH)/2.0);
        double limit=ratio>=1?45:Math.toDegrees(Math.asin(Math.max(0,ratio)))-45;
        limit=Math.max(0,Math.min(32,limit*(exitClearance?.88:.75)));
        return wrap(rowHeading+clip(wrap(desired-rowHeading),limit));
    }

    // Inches. Positive left offset and yaw point toward the robot's left.
    static final double LENS_LEFT_IN=0, LENS_LEFT_DEG=0, BALL_RADIUS_IN=1.5;
    static final class Mount {
        final double left,yaw,pitch;
        Mount(double l,double y,double p){left=l;yaw=Math.toRadians(y);pitch=Math.toRadians(p);}
    }
    static Mount defaults(){return new Mount(LENS_LEFT_IN,LENS_LEFT_DEG,NAV_CAMERA_PITCH_DEG);}
    static volatile Mount mount=defaults();
    static final class Aim {
        final double gap,left,range,bearing;
        Aim(double forward,double lateral,double lensRange){
            gap=forward-CENTER_TO_ROLLERS_IN;left=lateral;range=lensRange;
            bearing=Math.toDegrees(Math.atan2(left,forward));
        }
        String label(){if(!Double.isFinite(range))return String.format(Locale.US,"enc gap %.1f L%+.1f in",gap,left);return String.format(Locale.US,"lens %.1f gap %.1f L%+.1f in",range,gap,left);}
    }
    // Pinhole ray intersecting the horizontal plane at ball-center height.
    static double[] lensRay(double u,double v,double pitch,double height){
        double f=CENTER/Math.tan(Math.toRadians(NAV_CAMERA_HFOV/2));
        double q=(v-240)/f,down=Math.sin(pitch)+q*Math.cos(pitch);
        if(down<=.04)return null;
        double z=height/down;
        return new double[]{z*(Math.cos(pitch)-q*Math.sin(pitch)),z*(CENTER-u)/f};
    }
    static Aim locate(double u,double v,Mount m){
        double height=NAV_CAMERA_HEIGHT_IN-BALL_RADIUS_IN;
        double[] r=lensRay(u,v,m.pitch,height);
        if(r==null)return null;
        double c=Math.cos(m.yaw),s=Math.sin(m.yaw);
        Aim t=new Aim(NAV_CAMERA_FORWARD_IN+c*r[0]-s*r[1],m.left+s*r[0]+c*r[1],
                Math.sqrt(r[0]*r[0]+r[1]*r[1]+height*height));
        return t.gap>=-1&&t.gap<=60&&Double.isFinite(t.range)?t:null;
    }
    static boolean wholeBall(Ball b){
        if(b==null)return false;
        Rect r=b.r;double ratio=r.width/(double)Math.max(1,r.height);
        return r.x>2&&r.y>2&&r.x+r.width<638&&r.y+r.height<478&&ratio>.66&&ratio<1.48;
    }
    static Aim ballAim(Ball b){return wholeBall(b)?locate(b.x,b.y,mount):null;}
    static double axisX(double v){
        Mount m=mount;double[] r=lensRay(CENTER,v,m.pitch,NAV_CAMERA_HEIGHT_IN-BALL_RADIUS_IN);
        if(r==null)return CENTER;
        double f=CENTER/Math.tan(Math.toRadians(NAV_CAMERA_HFOV/2));
        double z=r[0]*Math.cos(m.pitch)+(NAV_CAMERA_HEIGHT_IN-BALL_RADIUS_IN)*Math.sin(m.pitch);
        return CENTER+f*(m.left+r[0]*Math.sin(m.yaw))/(z*Math.cos(m.yaw));
    }
    // Fit yaw, pitch and lateral translation using two known points on the
    // roller centerline. Reject inconsistent distances or excessive rotation.
    static Mount fitMount(double nu,double nv,double fu,double fv){
        if(nv-fv<35)return null;
        double best=1.5;Mount result=null;
        for(int i=50;i<=550;i++){
            double p=Math.toRadians(i/10.0),height=NAV_CAMERA_HEIGHT_IN-BALL_RADIUS_IN;
            double[] n=lensRay(nu,nv,p,height),f=lensRay(fu,fv,p,height);
            if(n==null||f==null)continue;
            double a=-Math.atan2(f[1]-n[1],f[0]-n[0]),c=Math.cos(a),s=Math.sin(a);
            double l=-s*n[0]-c*n[1];
            if(Math.abs(l)>7||Math.abs(Math.toDegrees(a))>25)continue;
            double d=NAV_CAMERA_FORWARD_IN-CENTER_TO_ROLLERS_IN;
            double err=Math.hypot(d+c*n[0]-s*n[1]-10,d+c*f[0]-s*f[1]-22);
            if(err<best){best=err;result=new Mount(l,Math.toDegrees(a),i/10.0);}
        }
        return result;
    }
    Ball nearRef=null;boolean prevNear,prevFar;
    String calState="DEFAULT - L stick click 10 in, R click 22 in";
    void calibrateA1(Frame f){
        boolean l=gamepad1.left_stick_button,r=gamepad1.right_stick_button;
        boolean nearClick=l&&!prevNear,farClick=r&&!prevFar;
        prevNear=l;prevFar=r;
        if(nearClick||farClick){
            Ball b=freshNavFrame(f)&&f.balls.size()==1?f.balls.get(0):null;
            if(!wholeBall(b))calState="RETRY - need one whole ball";
            else if(nearClick){nearRef=b;calState="10 saved - now R click 22 in";}
            else if(nearRef==null)calState="First L click at 10 in";
            else{
                Mount m=fitMount(nearRef.x,nearRef.y,b.x,b.y);
                if(m==null)calState="RETRY - verify 10 and 22 in";
                else{mount=m;calState="CAL OK - this run only";nearRef=null;}
            }
        }
        telemetry.addData("Lens setup",calState);
        telemetry.addData("Left in / yaw L / pitch down","%.2f / %.1f / %.1f",
                mount.left,Math.toDegrees(mount.yaw),Math.toDegrees(mount.pitch));
        if(vision!=null)vision.overlay=calState;
        if(freshNavFrame(f)&&f.balls.size()==1){
            Aim t=ballAim(f.balls.get(0));if(t!=null)telemetry.addData("A1 test",t.label());
        }
    }
    double gardenCameraAngle(Ball b){
        Aim t=ballAim(b);
        if(t!=null)return t.bearing;
        return Math.toDegrees(Math.atan((axisX(b.y)-b.x)/
                (CENTER/Math.tan(Math.toRadians(NAV_CAMERA_HFOV/2)))));
    }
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
        boolean nearWall=rowOffset*inward< -6;
        double value=bottom-.32*Math.abs(ball.x-axisX(ball.y))
                -Math.min(55,clipped*2.1);
        if(ahead)value+=30;
        if(isolated)value+=18;
        if(infield && clipped<15)value+=12;
        // Prefer the near end of the row over a distant centered ball.
        // A lower image edge is a proximity estimate, not a range sensor.
        if(nearWall&&clipped<12){
            value+=36+.65*Math.max(0,bottom-280)+.14*Math.max(0,CENTER-ball.x);
        }
        if(ball.id==lastId)value+=pickupInProgress?48:22;
        // Temporarily prefer another available ball if the last scoop failed.
        // If this is the only ball visible, it can still win the ranking.
        if(ball.id==failedId && now<avoidUntil)value-=65;
        return value;
    }

    // Take over early if the outbound waypoint controller stalls close to A1.
    boolean gardenPickupReady(double rowHeading){
        return active()&&navFits(x,y,h)&&side*x>=20&&side*y>=49&&
                Math.abs(wrap(h-rowHeading))<=35;
    }
    boolean approachGarden(double rowHeading){
        if(gardenTransitToRow(rowHeading))return true;
        robot.stopDrive();updatePose();
        if(gardenPickupReady(rowHeading)){
            mapWarning="Garden waypoint incomplete - pickup controller taking over";
            failure="";return true;
        }
        // Retry once from actual pose if in the garden end zone. Do not
        // resume from an invalid pose or cross the hive during recovery.
        if(!active()||!navFits(x,y,h)||side*y<42||match.seconds()>collectionDeadline()-3)
            return false;
        if(side*x>=20&&side*y>=49&&returnSweepFits(x,y,h,rowHeading)
                &&returnTurnBounded(rowHeading,4,Math.min(collectionDeadline(),match.seconds()+1.0))
                &&gardenPickupReady(rowHeading)){
            failure="";return true;
        }
        double tx=side*GARDEN_APPROACH_X,ty=side*GARDEN_TURNING_Y;
        if(gardenForwardMergeFits(tx,ty,rowHeading)&&leg(tx,ty,false,true)){
            if(turn(rowHeading,4)||gardenPickupReady(rowHeading)){
                failure="";return true;
            }
        }
        return gardenPickupReady(rowHeading);
    }

    static final double GARDEN_RETRY_STALL_SEC=.70;
    static final double GARDEN_RETRY_BACK_POWER=.30;
    static final double GARDEN_RETRY_MAX_IN=8;
    static final int GARDEN_RETRY_LIMIT=7;
    int gardenRetries=0,gardenConsecutiveNoMove=0;
    // Choose a reverse line from the actual pose. Prefer a wallward
    // intake heading, so reversing increases clearance on the side wall.
    // This is bounded blind reverse in the coordinated garden only.
    double[] gardenRetreatChoice(double rowHeading,int retry){
        double wallward=Math.signum(side)*Math.cos(Math.toRadians(rowHeading));
        // RED needs a positive yaw offset; BLUE uses the same local yaw
        // sign after the 180-degree alliance mirror.
        double best=-Double.MAX_VALUE;double[] choice=null;
        double requested=retry%2==0?6:GARDEN_RETRY_MAX_IN;
        for(double distance:new double[]{requested,4.5,3,1.5}){
            for(double offset:new double[]{25,18,12,8,4,0,-4,-8,wrap(h-rowHeading)/wallward}){
                double heading=wrap(rowHeading+wallward*offset);
                double tx=x-distance*Math.cos(Math.toRadians(heading));
                double ty=y-distance*Math.sin(Math.toRadians(heading));
                if(side*tx<12||side*ty<44||
                        !returnSweepFits(x,y,h,heading)||!returnSegmentFits(x,y,tx,ty,heading))continue;
                double score=distance-1.5*Math.abs(Math.abs(ty)-(retry%2==0?54.0:52.0))-.08*Math.abs(wrap(heading-h));
                if(score>best){best=score;choice=new double[]{heading,distance,tx,ty};}
            }
        }
        return choice;
    }
    boolean retryGardenPickup(double rowHeading,double deadline,int retry){
        robot.stopDrive();updatePose();
        if(!active()||!navFits(x,y,h)||side*y<44||match.seconds()>deadline-.35)return false;
        double bx=x,by=y;
        double[] retreat=gardenRetreatChoice(rowHeading,retry);
        if(retreat==null)return false;
        double heading=retreat[0],distance=retreat[1];
        state="COLLECT - RETRY BACK";
        double localEnd=Math.min(deadline,match.seconds()+1.85);
        if(Math.abs(wrap(h-heading))>2&&
                !returnTurnBounded(heading,2,Math.min(localEnd,match.seconds()+.65)))return false;
        try{
            while(active()&&match.seconds()<localEnd){
                updatePose();
                if(!navFits(x,y,h))return false;
                double moved=Math.hypot(x-bx,y-by);
                if(moved>=distance-.35)break;
                double err=wrap(heading-h);
                // Never push against a wall or rotate blindly by 90 degrees.
                double limit=speedLimit(Math.max(0,distance-moved),DECEL);
                drive(-Math.min(GARDEN_RETRY_BACK_POWER,Math.max(.12,limit/TOP_SPEED)),
                        TURN_COMMAND_SIGN*clip(err*.035,.16));
                report(retreat[2],retreat[3]);sleep(15);
            }
        }finally{robot.stopDrive();updatePose();}
        return Math.hypot(x-bx,y-by)>=1.0;
    }

    // Distance along the side wall to the first pollen center.
    // This defines a staging limit only. Vision guides the actual scoop.
    static final double FIRST_POLLEN_FROM_END_IN=11.0;
    static final double CENTER_TO_ROLLERS_IN=LENGTH/2;
    static final double CAMERA_HANDOFF_GAP_IN=6.0;
    static final double FIRST_POLLEN_X=WALL-FIRST_POLLEN_FROM_END_IN;
    static final double HANDOFF_X=FIRST_POLLEN_X-CENTER_TO_ROLLERS_IN-CAMERA_HANDOFF_GAP_IN;
    static double approachRoom(double side,double x){
        return Math.max(0,HANDOFF_X-side*x);
    }
    int searchPasses=0,finalRaw=-1,finalFiltered=-1,finalVisible=-1;
    double searchInches=0;
    String lastGardenAction="Before pickup";
    // V36: stop advancing when the pollen passes to the side. Reacquire
    // from farther out instead of following the old fixed lane to the wall.
    // A1 only. A light incidental touch is possible. No bumper sensor
    // is configured. Never power through a rejected map or camera check.
    static final boolean GENTLE_WALL_PICKUP=true;
    static final double WALL_CREEP_POWER=.12, WALL_CREEP_IN=3.0;
    static final double WALL_CREEP_SEC=.85, WALL_STALL_SEC=.18;
    // Heading zero relative to the row is parallel to the side wall,
    // with the intake face parallel to the perpendicular end wall.
    // Use cardinal clearances for alignment and the full rotated footprint
    // in navFits for every command. Never reset odometry from a stall.
    static double wallAimOffset(double sideGap,double frontGap,double opticalOffset){
        double lane=clip((sideGap-1.75)*3.0,14);
        double blend=Math.max(0,Math.min(1,(frontGap-3.0)/10.0));
        double trim=clip(opticalOffset-lane,9);
        return blend*(lane+trim);
    }
    static final class WheelWatch {
        int left,right;double leftAt,rightAt;boolean armed;
        void start(int l,int r,double now){
            if(armed)return;
            left=l;right=r;leftAt=rightAt=now;armed=true;
        }
        String update(int l,int r,double now,double ticksPerInch){
            if(!armed)return "";
            if(!Double.isFinite(ticksPerInch)||ticksPerInch<=0)return "Encoder scale";
            double min=Math.max(2,ticksPerInch*.06);
            if((long)l-left>=min){left=l;leftAt=now;}
            if((long)r-right>=min){right=r;rightAt=now;}
            boolean ls=now-leftAt>=WALL_STALL_SEC,rs=now-rightAt>=WALL_STALL_SEC;
            return ls&&rs?"Both wheels stalled":ls?"Left wheel stalled":rs?"Right wheel stalled":"";
        }
    }
    String lastWheelStop="None";
    static boolean wallPickupReady(double clearance,double angle,double gap,boolean nearImage){
        return GENTLE_WALL_PICKUP&&clearance>=0&&clearance<=3.0&&Math.abs(angle)<=10&&
            (Double.isFinite(gap)?gap>=-1&&gap<=2.75:nearImage);
    }
    static String creepStop(double inches,double seconds,double stagnant,double yawError,boolean visible){
        if(!visible)return "Target lost";
        if(Math.abs(yawError)>3)return "Heading changed";
        if(inches>=WALL_CREEP_IN)return "Travel limit";
        if(seconds>=WALL_CREEP_SEC)return "Time limit";
        if(stagnant>=WALL_STALL_SEC)return "No wheel progress";
        return "";
    }
    static final double SCOOP_PUSH_IN=2.25, SCOOP_POWER=.19;
    static final int GARDEN_BLOCK_PERCENT=55;
    String gardenView="Waiting";
    String gardenResult="Not started";
    boolean gardenHold=false;
    // A large, close target can already overlap the rollers even if the
    // center of the blob misses the narrow long-range aiming tolerance.
    static boolean closeCapture(Ball b){
        if(b==null||b.area<1800||b.r.width<65||b.r.height<55||
            b.r.y+b.r.height<400||Math.abs(b.x-axisX(b.y))>96)return false;
        double overlap=Math.min(axisX(b.y)+HALF_WIDTH,b.r.x+b.r.width)-
                Math.max(axisX(b.y)-HALF_WIDTH,b.r.x);
        return overlap>=.70*b.r.width;
    }
    static boolean alignmentTimeout(double now,double started,boolean limited){
        return started>=0&&now-started>=(limited?.45:1.25);
    }
    String pickupNote="Waiting";
    void showPickup(String action){
        lastGardenAction=action;
        if(vision!=null)vision.overlay=action+"\n"+gardenView+"  raw/filtered "+finalRaw+"/"+finalFiltered+
                "  seen "+finalVisible+"\n"+pickupNote+"  count "+count+"  retries "+gardenRetries;
    }
    boolean holdGarden(String reason){
        robot.stopDrive();gardenHold=true;gardenResult=reason;failure=reason;showPickup(reason);return false;
    }
    // Only an isolated, distant edge reading may receive one moving
    // recheck. Never initiate motion from rest on an uncertain view.
    static final class EdgeEvidence {
        int last=-1,clean=2;
        double since=-1;
        boolean latched=false;
        boolean recheck(int number,double now,double age,Patch patch,boolean clear,boolean eligible){
            if(clear){
                if(last!=number&&++clean>=2){since=-1;latched=false;clean=2;}
                last=number;return false;
            }
            boolean repeated=number!=last&&since>=0;
            last=number;clean=0;
            if(since<0)since=now;
            if(!eligible||patch==null||patch.hits==0||patch.central||patch.near||
                    patch.score>=80||patch.hits>=3||repeated||age<0||age>.14||now-since>=.10)
                latched=true;
            return !latched;
        }
    }
    // Count distinct frames only. A single blocked/stale observation
    // stops travel immediately. Never time out on the first clear frame.
    static final class A1Gate {
        int last=-1,streak=0,needed=2;
        boolean accept(int frame,boolean clear,boolean mapped){
            if(!clear){last=frame;streak=0;needed=3;return false;}
            if(mapped)needed=3;
            if(frame!=last){last=frame;streak=Math.min(3,streak+1);}
            return streak>=needed;
        }
        void reset(){last=-1;streak=0;needed=3;}
    }
    String lastBlock="None";
    // The IMU supplies heading. Lateral clearance is odometry-based.
    static final boolean STRAIGHT_A1_PASS=true;
    static final double B1_A1_X=2*TILE_IN, A1_SIDE_GAP=1.25;
    static final double A1_LANE_Y=WALL-WIDTH/2-A1_SIDE_GAP;
    static final double A1_FRONT_LIMIT=WALL-LENGTH/2-.40;
    static double mergeAngle(double along,double lateral){
        double left=B1_A1_X-along;
        if(left<=1.0)return 0;
        double slope=1.7*(A1_LANE_Y-lateral)/Math.max(4,left);
        return clip(Math.toDegrees(Math.atan(slope)),28);
    }
    static double passPower(double remaining){
        if(remaining<=.15)return 0;
        return Math.min(remaining<=5?.12:.18,speedLimit(remaining,DECEL)/TOP_SPEED);
    }
    boolean straightGarden(double rowHeading){
        GardenCounter counter=new GardenCounter();
        WheelWatch wheels=new WheelWatch();
        double wheelScale=RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION;
        EdgeEvidence evidence=new EdgeEvidence();A1Gate gate=new A1Gate();
        int targetId=-1;
        long after=System.nanoTime();
        double deadline=collectionDeadline(),startX=x,startY=y,now=match.seconds();
        double stopped=-1,refused=-1,alignStarted=-1;
        boolean straight=false,advancing=false,aligned=false,mergeReady=false;
        double pivotStart=-1,settled=-1;
        gardenResult="B1 merge";searchPasses=1;
        robot.setFeeder(0);robot.setIntake(RobotHardware.INTAKE_POWER);
        try{
            while(active()&&match.seconds()<deadline){
                updatePose();now=match.seconds();
                if(!active()||!navFits(x,y,h))return holdGarden("A1 invalid pose");
                double along=side*x,lateral=side*y,remaining=A1_FRONT_LIMIT-along;
                double yaw=wrap(h-rowHeading);
                if(along<19||lateral<47||Math.abs(yaw)>36)return holdGarden("Outside B1/A1 lane");
                searchInches=entryTravel=Math.hypot(x-startX,y-startY);
                telemetry.addData("A1 boundary / side / end (in)","%.2f / %.2f / %.2f",
                        B1_A1_X-along,WALL-lateral-WIDTH/2,remaining+.40);
                telemetry.addData("A1 yaw error","%.1f",yaw);
                String stall=wheels.update(this.l,this.r,now,wheelScale);
                if(stopped<0&&(!stall.isEmpty()||remaining<=.52||count>=GARDEN_TARGET_COUNT)){
                    robot.stopDrive();advancing=false;wheels.armed=false;stopped=now;
                    if(!stall.isEmpty())lastWheelStop=stall;
                    gardenResult=!stall.isEmpty()?stall:count>=GARDEN_TARGET_COUNT?"Four estimated":"End wall limit";
                }
                if(stopped>=0){
                    robot.stopDrive();state="A1 - FINISH INTAKE";pickupNote=gardenResult;
                    int red=sensor.red(),green=sensor.green(),blue=sensor.blue();
                    counter.update(sensor.getDistance(DistanceUnit.CM),threshold,now,
                        red>blue*1.35&&green>blue*1.25&&red+green>=20,null,false,true,x,y,h);
                    count=counter.total();report(x,y);
                    if(now-stopped>=.45){
                        if(!lastWheelStop.equals("None")&&remaining>3.0)
                            return holdGarden("Early stop - "+lastWheelStop);
                        return count>=GARDEN_TARGET_COUNT;
                    }
                    sleep(12);continue;
                }
                Frame f=vision==null?null:vision.frame;
                boolean fresh=freshNavFrame(f)&&f.captured>=after&&f.gardenBlock>=0;
                Ball best=null;double score=-Double.MAX_VALUE;
                if(fresh)for(Ball ball:f.balls){
                    if(counter.countedCameraIds.contains(ball.id))continue;
                    double value=adaptivePollenScore(ball,f,rowHeading,-1,targetId,false,-1,0,now);
                    Aim candidate=ballAim(ball);
                    if(candidate!=null)value-=Math.min(80,candidate.gap*2.5);
                    if(ball.id==targetId)value+=30;
                    if(value>score){score=value;best=ball;}
                }
                Aim aimBall=ballAim(best);
                if(aimBall!=null)telemetry.addData("A1 ball",aimBall.label());
                int adjusted=fresh?f.gardenBlock:-1;
                Patch patch=fresh?f.rawPatch:null;
                if(fresh&&adjusted>=GARDEN_BLOCK_PERCENT&&best!=null&&
                        Math.abs(omega)*(System.nanoTime()-f.captured)*1e-9<3.0&&Math.abs(velocity)<10&&
                        (System.nanoTime()-f.captured)<200000000L)
                    {patch=new Patch();adjusted=gardenScore(f.gardenGrid,best,x,y,h,patch);}
                boolean wallMode=fresh&&adjusted<GARDEN_BLOCK_PERCENT&&f.gardenBlock>=GARDEN_BLOCK_PERCENT;
                boolean clearView=fresh&&adjusted<GARDEN_BLOCK_PERCENT;
                boolean eligible=fresh&&advancing&&!straight&&
                        gate.streak>=gate.needed&&velocity>0&&velocity<=8&&Math.abs(omega)<10&&
                        WALL-Math.max(Math.abs(x),Math.abs(y))-extent(h)>3;
                boolean checking=evidence.recheck(fresh?f.number:-1,now,
                        fresh?(System.nanoTime()-f.captured)*1e-9:1,patch,clearView,eligible);
                if(checking){
                    // No turn, no pickup push, and no bypass of motion guards.
                    boolean slow=drive(.10,0);
                    if(slow){
                        state="A1 - RECHECK EDGE";gardenView="EDGE RECHECK";
                        lastBlock=patch.label();pickupNote=lastBlock;vision.block=patch;
                        finalRaw=f.gardenBlock;finalFiltered=adjusted;finalVisible=f.balls.size();
                        telemetry.addData("A1 obstacle",lastBlock);report(x,y);sleep(10);continue;
                    }
                    evidence.latched=true;
                }
                boolean confirmed=gate.accept(fresh?f.number:-1,clearView,wallMode);
                if(!confirmed){robot.stopDrive();wheels.armed=false;}
                if(fresh&&!clearView&&patch!=null){
                    lastBlock=patch.label();vision.block=patch;
                }else if(vision!=null)vision.block=null;
                telemetry.addData("A1 clear frames",gate.streak+" / "+gate.needed);
                telemetry.addData("A1 last blocked patch",lastBlock);
                gardenView=!fresh?"STALE":!clearView?"BLOCKED "+patch.reason():wallMode?"MAPPED WALL + POLLEN":"CLEAR";
                finalRaw=fresh?f.gardenBlock:-1;finalFiltered=adjusted;finalVisible=fresh?f.balls.size():-1;
                pickupNote=best==null?"No target":aimBall==null?"Partial target":aimBall.label();
                telemetry.addData("A1 approach","%d runs / %.1f in",searchPasses,searchInches);
                telemetry.addData("A1 view",gardenView);
                telemetry.addData("A1 raw / filtered","%d / %d",fresh?f.gardenBlock:-1,adjusted);
                if(!clearView){pickupNote=fresh?lastBlock:"Waiting for fresh frame";}
                double cm=sensor.getDistance(DistanceUnit.CM);
                int r=sensor.red(),g=sensor.green(),b=sensor.blue();
                boolean yellow=r>b*1.35&&g>b*1.25&&r+g>=20;
                counter.update(cm,threshold,now,yellow,f,fresh,advancing&&clearView,x,y,h);
                count=counter.total();
                if(best!=null)targetId=best.id;
                if(count>=GARDEN_TARGET_COUNT){robot.stopDrive();advancing=false;wheels.armed=false;continue;}
                if(!confirmed||!freshNavFrame(f)){
                    robot.stopDrive();wheels.armed=false;advancing=false;refused=-1;alignStarted=-1;pivotStart=-1;settled=-1;
                    state=!fresh?"A1 - WAIT CAMERA":!clearView?"A1 - OBSTACLE":"A1 - CONFIRM CLEAR";
                    report(x,y);sleep(12);continue;
                }
                if(!straight&&along>=B1_A1_X-1.0){
                    straight=true;robot.stopDrive();wheels.armed=false;advancing=false;
                    alignStarted=now;state="B1/A1 - SQUARE TO WALL";report(x,y);sleep(15);continue;
                }
                if(straight&&!aligned){
                    if(alignStarted<0)alignStarted=now;
                    if(now-alignStarted>1.6)return holdGarden("B1/A1 alignment timeout");
                    if(!returnSweepFits(x,y,h,rowHeading))return holdGarden("B1/A1 alignment blocked");
                    if(Math.abs(yaw)>1.8){
                        drive(0,TURN_COMMAND_SIGN*Math.copySign(Math.max(.12,Math.min(.20,Math.abs(yaw)*.035)),-yaw));
                    }else{
                        robot.stopDrive();
                        if(Math.abs(omega)<10&&Math.abs(velocity)<1.5)aligned=true;
                    }
                    state="B1/A1 - SQUARE TO WALL";report(side*B1_A1_X,side*A1_LANE_Y);sleep(12);continue;
                }
                if(straight&&Math.abs(yaw)>6)return holdGarden("A1 lost parallel heading");
                double aim=straight?rowHeading:gardenLimitHeading(wrap(rowHeading+mergeAngle(along,lateral)),rowHeading);
                double err=wrap(aim-h);
                // Finish the initial pivot before arming the forward encoder
                // watchdog. The inside wheel runs backward during the pivot.
                if(!straight&&!mergeReady){
                    wheels.armed=false;advancing=false;
                    if(pivotStart<0)pivotStart=now;
                    if(now-pivotStart>2.5)return holdGarden("B1 pivot timeout");
                    if(!returnSweepFits(x,y,h,aim))return holdGarden("B1 pivot clearance");
                    if(Math.abs(err)>3){
                        settled=-1;
                        drive(0,TURN_COMMAND_SIGN*Math.copySign(Math.min(.26,Math.max(.13,Math.abs(err)*.015)),err));
                    }else{
                        robot.stopDrive();
                        if(Math.abs(omega)>7||Math.abs(velocity)>1)settled=-1;
                        else if(settled<0)settled=now;
                        else if(now-settled>=.08)mergeReady=true;
                    }
                    state="B1 - SETTLE PIVOT";report(x,y);sleep(12);continue;
                }
                double cap=straight?(remaining<=5?.12:.18):.26;
                if(wallMode)cap=Math.min(cap,.16);
                double power=straight?Math.min(passPower(remaining),cap):Math.min(.20,cap);
                double steer=TURN_COMMAND_SIGN*clip(err*.03,Math.max(0,(cap-.12)/2));
                power=Math.min(power,cap-Math.abs(steer));
                state=straight?"A1 - STRAIGHT INTAKE":"B1 - MERGE TO SIDE WALL";
                boolean accepted=drive(power,steer);
                entryCommands++;
                if(!accepted){
                    entryRefused++;robot.stopDrive();
                    if(refused<0)refused=now;
                    if(now-refused>.40)return holdGarden("Wall pass rejected / "+mapWarning);
                }else refused=-1;
                advancing=accepted&&power>0;
                if(advancing&&power-Math.abs(steer)>.04)wheels.start(this.l,this.r,now);
                else wheels.armed=false;
                approachLog=String.format(Locale.US,"side %.1f end %.1f yaw %.1f",WALL-lateral-WIDTH/2,remaining+.4,yaw);
                telemetry.addData("A1 lane",approachLog);
                report(side*(straight?A1_FRONT_LIMIT:B1_A1_X),side*A1_LANE_Y);sleep(12);
            }
            if(!active())return false;
            if(!advancing&&stopped<0)return holdGarden("A1 cutoff / "+gardenView);
            gardenResult="Pickup deadline";return count>=GARDEN_TARGET_COUNT;
        }finally{robot.stopDrive();robot.setIntake(0);updatePose();}
    }
    // ===================== V37 CORNER SCOOP =====================
    // Pollen sit in a row against the garden wall (y = side*WALL), starting
    // at the corner. Drive along the end wall (x = side*WALL) with the
    // intake square to the row, so the full intake width covers it.
    // MEASURE: frame-to-end-wall gap you want, and pollen row depth.
    static final boolean CORNER_SCOOP=true;
    static final double CORNER_SIDE_GAP=1.5;          // frame gap to end wall; allow for side protrusions
    static final double CORNER_LANE_X=WALL-WIDTH/2-CORNER_SIDE_GAP;
    static final double CORNER_TURN_X=57.0;           // 45-degree corner clears end wall here (69.73 < 70.67)
    static final double CORNER_STAGE_X=49.0, CORNER_STAGE_Y=44.0; // dog-leg around the hive
    static final double CORNER_TURN_ARRIVAL=.50;
    static final double[] CORNER_TURN_Y={30,32,34};   // 30 in from garden wall = ~31 in of merge
    static final double CORNER_TURN_TOL=4.0;          // push controller removes the rest
    static final double CORNER_TRANSIT_POWER=.55;
    static final double POLLEN_DEPTH_IN=3.0;          // pollen diameter against the wall
    static final double CORNER_CONTACT_MARGIN_IN=1.0;
    static final double CORNER_SQUARE_IN=6.0;         // be square this far before the row
    static final double CORNER_SLOW_IN=5.0;
    static final double CORNER_FRONT_STOP_IN=.60;     // estimated front gap at end of push
    static final double CORNER_MERGE_GAIN=10.0, CORNER_MERGE_MAX=20, CORNER_EXIT_TILT=25;
    // V38: stronger square-zone correction and a smaller wall margin settle
    // ~1.1 in off the end wall instead of ~1.5 in (navFits still guards).
    static final double CORNER_SQUARE_GAIN=4.0, CORNER_SQUARE_MAX=4.0, CORNER_TILT_MARGIN=.30;
    static final double CORNER_MIN_POWER=.12, CORNER_WALL_REFUSE_GAP=1.6;
    // V40 lookahead merge. Tilt toward the end wall is capped so the leading
    // corner keeps CORNER_WALL_MARGIN now AND after CORNER_PREVIEW_IN more travel.
    static final double CORNER_LOOKAHEAD_IN=14, CORNER_MAX_TILT=15;
    static final double CORNER_WALL_MARGIN=.75, CORNER_PREVIEW_IN=6;
    static final double CORNER_STEER_MAX=.16, CORNER_REFUSE_HOLD_SEC=1.0;
    // V41: odometry read ~5 in long at the pollen on the test field. The
    // slow, square and contact zones all start this much earlier. Reduce it
    // once drive calibration is verified (push 48 in, compare encoder inches).
    static final double CORNER_GAP_SLACK_IN=2.0; // V40 telemetry: odometry within ~1.5 in at the row
    // V42 timing. Garden-only mode has no later phase, so use the time.
    static final double CORNER_GARDEN_ONLY_DEADLINE=27.5; // V49: 1.5 s before the 29 s stop
    static final double CORNER_REPUSH_MIN_SEC=2.5;   // back-off + aim + push + dwell
    static final double CORNER_PRESS_POWER=.10;      // gentle hold while intake dwells
    // V43 push-through. Step power up while stuck; stop only when stuck at max.
    static final double CORNER_BOOST_STEP=.03, CORNER_BOOST_STEP_SEC=.35, CORNER_BOOST_MAX=.16;
    static final double CORNER_HARD_STALL_SEC=.70, CORNER_POWER_CAP=.30;
    // V45 speed regulation (in/s measured from encoders).
    static final double CORNER_APPROACH_SPEED=14.0, CORNER_CREEP_SPEED=5.0;
    static final double CORNER_SLOWDOWN_IN=6.0;      // creep speed this far before the pollen
    static final double CORNER_DECEL=30.0;           // in/s^2, braking into the creep point
    static final double CORNER_SLOW_AT_WALL_GAP=4.0; // V50: creep speed when the front is this far from the A1 wall
    static final double CORNER_FAST_POWER_CAP=.50;   // power ceiling before the slow zone
    static final double CORNER_TURNING_SPEED=8.0;    // speed while heading error > 8 deg
    // V47: let the final creep run past the ESTIMATED garden wall by up to
    // this much, so the physical wall (wheel stall) ends the push.
    static final double CORNER_OVERTRAVEL_IN=4.0, CORNER_OVERTRAVEL_MAX_YAW=5.0;
    // V48 sweep pushes after the first push: intake turned toward the corner.
    static final double[] CORNER_SWEEP_DEG={8,13,18}; // >18 deg cannot reach the row from 6 in back
    static final double CORNER_SWEEP_BACK_IN=5.0, CORNER_SWEEP_SEC=2.0, CORNER_SWEEP_DWELL_SEC=.50;
    // V49: contact = stopped at the row (below this speed for this long after real travel).
    static final double CORNER_STOPPED_SPEED=1.0, CORNER_STOPPED_SEC=.30, CORNER_STOPPED_MIN_TRAVEL=1.0;
    static final double CORNER_SWEEP_SPEED=7.0;
    static final double CORNER_SIDE_ALLOW_IN=3.0;   // observed ~3 in odometry offset from the end wall
    static final double CORNER_TRIM_RATE=.30, CORNER_TRIM_MAX=.20, CORNER_TRIM_MIN=-.10;
    static final double CORNER_APPROACH_POWER=.24, CORNER_SCOOP_POWER=.14;
    static final double CORNER_DWELL_SEC=.60, CORNER_STALL_SEC=.90, CORNER_PUSH_SEC=20.0; // effectively off; collection deadline governs // V40: ~31 in merge
    static final int CORNER_REPUSH_LIMIT=3;
    static final double CORNER_REPUSH_BACK_IN=3.0;
    static final double CORNER_REPUSH_SHIFT_IN=.75; // each re-push lane moves this far from the end wall

    // Offset limit so the rotated footprint keeps 'margin' to every wall.
    double cornerLimitHeading(double desired,double laneHeading,double margin){
        double space=Math.min(Math.min(WALL-Math.abs(x),WALL-Math.abs(y)),side*x-CENTER_BUFFER)-margin;
        double ratio=space/(Math.hypot(WIDTH,LENGTH)/2.0);
        double limit=ratio>=1?45:Math.toDegrees(Math.asin(Math.max(0,Math.min(1,ratio))))-45;
        limit=Math.max(0,Math.min(25,limit));
        return wrap(laneHeading+clip(wrap(desired-laneHeading),limit));
    }
    boolean cornerTransit(double laneHeading){
        robot.setIntake(0);state="CORNER TRANSIT";
        if(side==wallSide){
            // Same first move V36 already ran successfully.
            double clearanceY=wallSide*44.0;
            if(!routeFits(side*TURN_X,clearanceY))clearanceY=wallSide*41.0;
            if(!leg(side*TURN_X,clearanceY,true,true))return false;
        }else{
            if(!leg(side*TURN_X,wallSide*41,true,true))return false;
            if(!leg(side*LANE_X,wallSide*41,false,true)||
                    !leg(side*LANE_X,side*CORNER_TURN_Y[0],false,true))return false;
        }
        updatePose();
        return cornerToTurnPoint(laneHeading);
    }
    // Fixed-line legs to the turn point (direct, or dog-leg via the stage
    // point when the direct line crosses the hive), then a 4-degree turn.
    boolean cornerLineFits(double tx,double ty){
        double bearing=Math.toDegrees(Math.atan2(ty-y,tx-x));
        return returnSweepFits(x,y,h,bearing)&&returnLineFits(tx,ty,bearing);
    }
    boolean cornerToTurnPoint(double laneHeading){
        updatePose();
        legPowerCap=CORNER_TRANSIT_POWER;
        try{
            for(double cy:CORNER_TURN_Y){
                double tx=side*CORNER_TURN_X,ty=side*cy;
                double sx=side*CORNER_STAGE_X,sy=side*CORNER_STAGE_Y;
                double fb=Math.toDegrees(Math.atan2(ty-sy,tx-sx));
                boolean direct=cornerLineFits(tx,ty);
                boolean viaStage=!direct&&Math.hypot(sx-x,sy-y)>1.25&&cornerLineFits(sx,sy)&&
                        returnSweepFits(sx,sy,Math.toDegrees(Math.atan2(sy-y,sx-x)),fb)&&
                        returnSegmentFits(sx,sy,tx,ty,fb);
                if(!direct&&!viaStage)continue;
                double finalBearing=direct?Math.toDegrees(Math.atan2(ty-y,tx-x)):fb;
                if(!returnSweepFits(tx,ty,finalBearing,laneHeading))continue;
                if(viaStage){
                    state="CORNER - TO STAGE";
                    if(!leg(sx,sy,false,true))return false;
                    updatePose();
                }
                state="CORNER - TO TURN POINT";
                fixedArrival=CORNER_TURN_ARRIVAL;
                try{if(!leg(tx,ty,false,true))return false;}finally{fixedArrival=-1;}
                updatePose();
                state="CORNER - FACE POLLEN ROW";
                if(!returnSweepFits(x,y,h,laneHeading))return halt("Corner turn has no clearance");
                return turn(laneHeading,CORNER_TURN_TOL);
            }
        }finally{legPowerCap=1;}
        return halt("No mapped path to corner turn point");
    }
    // Largest tilt toward the end wall whose leading corner keeps the margin
    // now and after 'preview' more inches of travel at that tilt.
    double cornerSafeTilt(double u,double preview){
        double best=0;
        for(double t=0;t<=CORNER_MAX_TILT+1e-9;t+=.5){
            double r=Math.toRadians(t);
            if(u+preview*Math.sin(r)+extent(t)<=WALL-CORNER_WALL_MARGIN)best=t;else break;
        }
        return best;
    }
    boolean cornerReady(double laneHeading){
        return active()&&navFits(x,y,h)&&side*x>=54&&side*y>=30&&
                Math.abs(wrap(h-laneHeading))<=12;
    }
    boolean approachCorner(double laneHeading){
        if(cornerTransit(laneHeading))return true;
        robot.stopDrive();updatePose();
        if(!active())return false;
        if(cornerReady(laneHeading)){
            mapWarning="Corner transit incomplete - scoop taking over";failure="";return true;
        }
        // Stalled partway along the transit line: one retry from the measured pose.
        if(side*x>=15&&side*y>=26&&side*y<=50&&match.seconds()<collectionDeadline()-4){
            failure="";mapWarning="Corner transit retry from measured pose";
            if(cornerToTurnPoint(laneHeading))return true;
            robot.stopDrive();updatePose();
            if(cornerReady(laneHeading)){failure="";return true;}
        }
        // One bounded re-turn from the measured pose near the turn point.
        if(side*x>=54&&side*y>=30&&match.seconds()<collectionDeadline()-3&&
                returnSweepFits(x,y,h,laneHeading)&&
                returnTurnBounded(laneHeading,2,match.seconds()+1.2)&&cornerReady(laneHeading)){
            failure="";return true;
        }
        return false;
    }
    void cornerCount(GardenCounter c,double now){
        Frame f=vision==null?null:vision.frame;
        boolean fresh=freshNavFrame(f);
        int rr=sensor.red(),gg=sensor.green(),bb=sensor.blue();
        c.update(sensor.getDistance(DistanceUnit.CM),threshold,now,
                rr>bb*1.35&&gg>bb*1.25&&rr+gg>=20,f,fresh,true,x,y,h);
        count=c.total();
        finalVisible=fresh?f.balls.size():-1;
    }
    // One straight push. Returns why it ended, or "" after holdGarden().
    String cornerPush(GardenCounter counter,WheelWatch wheels,double scale,
                      double laneHeading,double deadline,double laneX){
        double start=match.seconds(),best=Double.POSITIVE_INFINITY,bestAt=start,refused=-1;
        double trim=0,lastLoop=start,slowSince=-1;
        robot.setIntake(RobotHardware.INTAKE_POWER); // intake on for the whole push
        double sx=x,sy=y;
        wheels.armed=false;
        while(active()&&match.seconds()<deadline){
            updatePose();double now=match.seconds();
            if(!navFits(x,y,h)){holdGarden("Corner pose invalid");return "";}
            double u=side*x,v=side*y,gap=WALL-v-LENGTH/2,yaw=wrap(h-laneHeading);
            if(u<52||v<28||Math.abs(yaw)>25){holdGarden("Outside corner lane");return "";}
            entryTravel=searchInches=Math.hypot(x-sx,y-sy);
            boolean contact=gap<=POLLEN_DEPTH_IN+CORNER_SLOWDOWN_IN+CORNER_GAP_SLACK_IN;
            cornerCount(counter,now); // telemetry only; never ends the push early
            // V47: square + in the slow zone -> allow creeping to the real wall.
            // Sticky once near the wall, so a small yaw wobble there cannot
            // invalidate a pose that is already past the estimated wall.
            if(contact&&Math.abs(yaw)<=CORNER_OVERTRAVEL_MAX_YAW)cornerOvertravel=CORNER_OVERTRAVEL_IN;
            else if(gap>CORNER_FRONT_STOP_IN+2)cornerOvertravel=0;
            if(gap<=-CORNER_OVERTRAVEL_IN+.3)return "Overtravel limit (estimated)";
            double loopDt=Math.max(0,Math.min(.1,now-lastLoop));lastLoop=now;
            boolean maxed=trim>=CORNER_TRIM_MAX-1e-9;
            String stall=wheels.update(this.l,this.r,now,scale);
            if(!stall.isEmpty()){
                lastWheelStop=stall;wheels.armed=false;
                if(!maxed){trim=Math.min(CORNER_TRIM_MAX,trim+.04);bestAt=now;}
                else if(contact)return "Contact - "+stall+" at max push";
                else{holdGarden("Corner stall before pollen at max push - "+stall);return "";}
            }
            if(gap<best-.1){best=gap;bestAt=now;}
            // V49: at the row and stopped -> contact now, no 1.4 s wait.
            if(contact&&searchInches>CORNER_STOPPED_MIN_TRAVEL&&Math.abs(velocity)<CORNER_STOPPED_SPEED){
                if(slowSince<0)slowSince=now;
                if(now-slowSince>=CORNER_STOPPED_SEC)return "Contact - stopped at row";
            }else slowSince=-1;
            // Stuck: push harder instead of stopping.
            if(maxed&&now-bestAt>CORNER_HARD_STALL_SEC){
                if(contact)return "Contact - no progress at max push";
                holdGarden("Corner progress timeout at max push / "+approachLog);return "";
            }
            if(now-start>CORNER_PUSH_SEC){
                if(contact)return "Push time limit";
                holdGarden("Corner push timeout");return "";
            }
            // V40: lookahead merge, tilt capped by predicted corner clearance.
            double tilt=-yaw; // + = leading corner toward the end wall
            double safe=cornerSafeTilt(u,Math.min(CORNER_PREVIEW_IN,Math.max(0,gap-CORNER_FRONT_STOP_IN)));
            double d=gap>POLLEN_DEPTH_IN+CORNER_SQUARE_IN+CORNER_GAP_SLACK_IN
                    ?Math.toDegrees(Math.atan2(laneX-u,CORNER_LOOKAHEAD_IN))
                    :clip(CORNER_SQUARE_GAIN*(laneX-u),CORNER_SQUARE_MAX);
            // Final zone: straight or away from the end wall, never toward it.
            if(gap<=POLLEN_DEPTH_IN+CORNER_SQUARE_IN+CORNER_GAP_SLACK_IN)d=Math.min(d,0);
            if(d>0)d=Math.min(d,safe);
            d=Math.max(d,-CORNER_MAX_TILT);
            double aim=wrap(laneHeading-d);
            double err=wrap(aim-h);
            // V46 speed profile: fast until the slow zone, smooth decel to
            // creep speed 6 in before the pollen, creep in. Feed-forward on
            // the target speed plus a trim on measured encoder speed.
            double room=gap-CORNER_SLOW_AT_WALL_GAP; // V50: brake late, creep from 4 in
            double want=room>0?Math.min(CORNER_APPROACH_SPEED,
                    Math.sqrt(CORNER_CREEP_SPEED*CORNER_CREEP_SPEED+2*CORNER_DECEL*room))
                    :CORNER_CREEP_SPEED;
            if(Math.abs(err)>8)want=Math.min(want,CORNER_TURNING_SPEED);
            if(velocity<want-1.0)trim=Math.min(CORNER_TRIM_MAX,trim+CORNER_TRIM_RATE*loopDt);
            else if(velocity>want+1.5)trim=Math.max(CORNER_TRIM_MIN,trim-CORNER_TRIM_RATE*loopDt);
            double power=Math.max(.10,Math.min(room>0?CORNER_FAST_POWER_CAP:CORNER_POWER_CAP,
                    want/TOP_SPEED+trim));
            double steer=TURN_COMMAND_SIGN*clip(err*.035,contact?.05:CORNER_STEER_MAX);
            // Tilted past the safe angle (or last move refused): straighten in place.
            boolean straighten=!contact&&(tilt>safe+3||Math.abs(err)>12||refused>=0);
            if(straighten){
                power=0;
                steer=TURN_COMMAND_SIGN*Math.copySign(Math.min(.22,Math.max(.12,Math.abs(err)*.015)),err);
                if(Math.abs(err)<2)steer=0;
                bestAt=now; // straightening is not a stall
            }
            state=contact?"CORNER - SCOOP ROW":"CORNER - APPROACH ROW";
            boolean ok=drive(power,steer);entryCommands++;
            if(!ok){
                entryRefused++;robot.stopDrive();wheels.armed=false;
                // At the wall a braking-limit refusal is the normal finish.
                if(contact&&gap<=CORNER_WALL_REFUSE_GAP)return "Front at wall (braking limit)";
                if(refused<0)refused=now;
                if(now-refused>CORNER_REFUSE_HOLD_SEC){
                    if(contact)return "Map limit at row";
                    holdGarden("Corner drive rejected / "+mapWarning);return "";
                }
            }else refused=-1;
            if(ok&&contact&&power-Math.abs(steer)>.06)wheels.start(this.l,this.r,now);
            else if(!contact)wheels.armed=false;
            approachLog=String.format(Locale.US,"side %.2f front %.2f yaw %.1f safe %.0f pwr %.2f v %.1f/%.0f",WALL-u-WIDTH/2,gap,yaw,safe,power,velocity,want);
            pickupNote=approachLog;
            telemetry.addData("Corner lane",approachLog);
            report(side*laneX,side*(WALL-LENGTH/2-CORNER_FRONT_STOP_IN));sleep(12);
        }
        return active()?"Collection deadline":"";
    }
    void cornerDwell(GardenCounter c,double deadline,boolean press,double laneHeading,double seconds){
        robot.stopDrive();state=press?"CORNER - INTAKE + LIGHT PRESS":"CORNER - INTAKE DWELL";
        double end=Math.min(deadline,match.seconds()+seconds);
        try{
            while(active()&&match.seconds()<end){
                updatePose();cornerCount(c,match.seconds());
                // Keep the rollers on the pollen; drive() still applies every map check.
                if(press&&!drive(CORNER_PRESS_POWER,TURN_COMMAND_SIGN*clip(wrap(laneHeading-h)*.02,.03)))
                    {robot.stopDrive();press=false;}
                report(x,y);sleep(12);
            }
        }finally{robot.stopDrive();}
    }
    // Short straight reverse down the lane we just drove. Intake keeps running.
    boolean cornerBackOff(double laneHeading,double deadline,double backIn){
        updatePose();double bx=x,by=y,end=Math.min(deadline-1.0,match.seconds()+1.2);
        state="CORNER - BACK OFF";
        try{
            while(active()&&match.seconds()<end){
                updatePose();if(!navFits(x,y,h))return false;
                double moved=Math.hypot(x-bx,y-by);
                if(moved>=backIn-.3)break;
                double err=wrap(laneHeading-h);
                double p=Math.min(GARDEN_RETRY_BACK_POWER,Math.max(.13,
                        speedLimit(backIn-moved,DECEL)/TOP_SPEED));
                if(!drive(-p,TURN_COMMAND_SIGN*clip(err*.03,.08))){robot.stopDrive();break;}
                report(x,y);sleep(12);
            }
        }finally{robot.stopDrive();updatePose();}
        return Math.hypot(x-bx,y-by)>=1.5;
    }
    // V48: one angled creep into the row with the intake turned toward the
    // corner. Heading is held; ends on contact (stall at max power), map or
    // overtravel limit, its own time limit, or the collection deadline.
    String cornerSweepPush(GardenCounter counter,WheelWatch wheels,double scale,
                           double aim,double deadline){
        updatePose();
        cornerOvertravel=CORNER_OVERTRAVEL_IN;cornerSideAllow=CORNER_SIDE_ALLOW_IN;
        state="CORNER - SWEEP AIM";
        if(Math.abs(wrap(aim-returnHeading()))>2&&
                !returnTurnBounded(aim,2.5,Math.min(deadline,match.seconds()+1.2))){
            updatePose();
            if(!active()||!navFits(x,y,h))return "Sweep aim refused";
            aim=returnHeading(); // push along the heading actually reached
        }
        double start=match.seconds(),bestAt=start,bestS=0,trim=0,lastLoop=start,refused=-1,slowSince=-1;
        double sx=x,sy=y,ux=Math.cos(Math.toRadians(aim)),uy=Math.sin(Math.toRadians(aim));
        wheels.armed=false;
        while(active()&&match.seconds()<deadline){
            updatePose();double now=match.seconds();
            double loopDt=Math.max(0,Math.min(.1,now-lastLoop));lastLoop=now;
            if(!navFits(x,y,h))return "Sweep pose limit";
            double gap=WALL-side*y-LENGTH/2,along=(x-sx)*ux+(y-sy)*uy;
            cornerCount(counter,now);
            if(gap<=-CORNER_OVERTRAVEL_IN+.3)return "Sweep overtravel limit";
            if(now-start>CORNER_SWEEP_SEC)return "Sweep time limit";
            boolean maxed=trim>=CORNER_TRIM_MAX-1e-9;
            String stall=wheels.update(this.l,this.r,now,scale);
            if(!stall.isEmpty()){
                wheels.armed=false;lastWheelStop=stall;
                if(!maxed){trim=Math.min(CORNER_TRIM_MAX,trim+.04);bestAt=now;}
                else return "Sweep contact - "+stall;
            }
            if(along>bestS+.1){bestS=along;bestAt=now;}
            if(along>CORNER_STOPPED_MIN_TRAVEL&&Math.abs(velocity)<CORNER_STOPPED_SPEED){
                if(slowSince<0)slowSince=now;
                if(now-slowSince>=CORNER_STOPPED_SEC)return "Sweep contact - stopped";
            }else slowSince=-1;
            if(maxed&&now-bestAt>CORNER_HARD_STALL_SEC)return "Sweep contact - no progress";
            if(velocity<CORNER_SWEEP_SPEED-1.0)trim=Math.min(CORNER_TRIM_MAX,trim+CORNER_TRIM_RATE*loopDt);
            else if(velocity>CORNER_SWEEP_SPEED+1.5)trim=Math.max(CORNER_TRIM_MIN,trim-CORNER_TRIM_RATE*loopDt);
            double power=Math.max(.10,Math.min(CORNER_POWER_CAP,CORNER_SWEEP_SPEED/TOP_SPEED+trim));
            double steer=TURN_COMMAND_SIGN*clip(wrap(aim-h)*.03,.06);
            state="CORNER - SWEEP PUSH";
            boolean ok=drive(power,steer);entryCommands++;
            if(!ok){
                entryRefused++;robot.stopDrive();wheels.armed=false;
                if(refused<0)refused=now;
                if(now-refused>.30)return "Sweep map limit";
            }else{
                refused=-1;
                if(power-Math.abs(steer)>.06)wheels.start(this.l,this.r,now);
            }
            approachLog=String.format(Locale.US,"sweep %.0f deg moved %.1f front %.2f pwr %.2f v %.1f",
                    wrap(aim-side*90),along,gap,power,velocity);
            pickupNote=approachLog;telemetry.addData("Corner sweep",approachLog);
            report(x,y);sleep(12);
        }
        return "Collection deadline";
    }
    boolean cornerGarden(double laneHeading){
        GardenCounter counter=new GardenCounter();
        WheelWatch wheels=new WheelWatch();
        double scale=RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION;
        double deadline=collectionDeadline();
        int pushes=0;
        gardenResult="Corner push";searchPasses=0;
        robot.setFeeder(0);robot.setIntake(RobotHardware.INTAKE_POWER);
        try{
            while(active()&&match.seconds()<deadline){
                searchPasses=++pushes;
                String end;double aim=laneHeading;
                if(pushes==1){
                    end=cornerPush(counter,wheels,scale,laneHeading,deadline,CORNER_LANE_X);
                }else{
                    // Turn the intake toward the corner (clockwise for RED,
                    // mirrored for BLUE): heading = lane - angle.
                    aim=wrap(laneHeading-CORNER_SWEEP_DEG[pushes-2]);
                    end=cornerSweepPush(counter,wheels,scale,aim,deadline);
                }
                if(gardenHold||!active())return false;
                gardenResult=gardenResult.startsWith("Push")?gardenResult+" | "+pushes+": "+end:"Push 1: "+end;
                boolean press=end.contains("contact")||end.contains("Contact");
                cornerDwell(counter,deadline,press,aim,pushes==1?CORNER_DWELL_SEC:CORNER_SWEEP_DWELL_SEC);
                // The pickup estimate has shown false counts, so it does not
                // cancel sweeps; only time and the sweep list end collection.
                if(pushes>CORNER_SWEEP_DEG.length||deadline-match.seconds()<CORNER_REPUSH_MIN_SEC)break;
                gardenRetries++;
                updatePose();
                if(!cornerBackOff(returnHeading(),deadline,CORNER_SWEEP_BACK_IN))break;
            }
            return count>=GARDEN_TARGET_COUNT;
        }finally{robot.stopDrive();robot.setIntake(0);updatePose();cornerOvertravel=0;cornerSideAllow=0;}
    }
    // Reverse out of the corner, tilting away from the end wall, until the
    // robot has room for any turn. Replaces V36's along-the-row exit.
    boolean cornerExit(){
        robot.stopDrive();updatePose();
        // Pose may sit up to CORNER_OVERTRAVEL_IN past the estimated wall.
        cornerOvertravel=CORNER_OVERTRAVEL_IN;cornerSideAllow=CORNER_SIDE_ALLOW_IN;
        double lane=side*90,sx=x,sy=y,maxXY=WALL-extent(45)-.60;
        ElapsedTime timer=new ElapsedTime();
        exitClearance=true;
        try{
            while(active()&&timer.seconds()<2.8){
                updatePose();
                if(!navFits(x,y,h)||side*y<36||Math.abs(wrap(h-lane))>35)
                    return fail("Corner exit pose outside limits");
                if(Math.abs(x)<=maxXY&&Math.abs(y)<=maxXY&&returnSweepFits(x,y,h,wrap(h+180))){
                    robot.stopDrive();
                    if(Math.abs(velocity)<1.5&&Math.abs(omega)<7)return true;
                    sleep(12);continue;
                }
                double left=MAX_EXIT_IN-Math.hypot(x-sx,y-sy);
                if(left<.40)return fail("Corner reverse limit reached");
                double aim=cornerLimitHeading(wrap(lane-CORNER_EXIT_TILT),lane,.35);
                double err=wrap(aim-h);
                double p=Math.min(REVERSE_CAP,Math.max(.13,speedLimit(left-.3,DECEL)/TOP_SPEED));
                if(Math.abs(velocity)>speedLimit(left,DECEL))robot.stopDrive();
                else drive(-p,TURN_COMMAND_SIGN*clip(err*.030,.16));
                state="CORNER - LIMITED REVERSE";
                report(sx,sy);sleep(12);
            }
            return halt("Corner exit timed out");
        }finally{exitClearance=false;robot.stopDrive();updatePose();cornerOvertravel=0;cornerSideAllow=0;}
    }
    // ============================================================

    boolean collectRow(double rowHeading){
        GardenCounter counter=new GardenCounter();
        double deadline=collectionDeadline(),now=match.seconds(),lastMotion=now;
        double px=x,py=y,waitSince=-1,lostSince=-1,pressedAt=-1,pushX=0,pushY=0;
        EdgeEvidence evidence=new EdgeEvidence();
        A1Gate gate=new A1Gate();int targetId=-1,failedId=-1;
        long after=System.nanoTime();
        boolean advancing=false,pushing=false,seen=false,dwell=false;
        boolean foundAny=false,searching=true;
        double stepX=x,stepY=y,stepStart=now;
        gardenResult="Searching";approachLog="Waiting for first clear frames";
        double pushHeading=h,avoidUntil=-1;
        double alignSince=-1;
        boolean shortScoop=false,creep=false;
        WheelWatch wheels=new WheelWatch();
        double wheelScale=RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION;
        double creepMark=0,creepTime=0,creepStopped=-1;
        String creepReason="";
        double lastClose=-10,lastCloseH=0,lastCloseX=0,lastCloseY=0;
        int lastCloseId=-1,rangeId=-1;
        double rangeX=0,rangeY=0,rangeTime=-10;
        int closeFrames=0,closeFrame=-1,closeId=-1;
        robot.setFeeder(0);robot.setIntake(RobotHardware.INTAKE_POWER);
        try{
            while(active()&&match.seconds()<deadline){
                updatePose();now=match.seconds();
                if(!active()||!navFits(x,y,h))return holdGarden("Garden pose invalid");
                String stall=wheels.update(this.l,this.r,now,wheelScale);
                if(!stall.isEmpty()){
                    robot.stopDrive();wheels.armed=false;advancing=false;
                    lastWheelStop=stall;
                    // Dwell without drive torque, then use the existing
                    // bounded retreat unless a pickup was counted.
                    pushing=true;creep=true;dwell=true;creepStopped=now;creepReason=stall;
                }
                Frame f=vision==null?null:vision.frame;
                boolean fresh=freshNavFrame(f)&&f.captured>=after&&f.gardenBlock>=0;
                Ball best=null;double score=-Double.MAX_VALUE;
                if(fresh)for(Ball ball:f.balls){
                    if(counter.countedCameraIds.contains(ball.id))continue;
                    double value=adaptivePollenScore(ball,f,rowHeading,-1,targetId,pushing,failedId,avoidUntil,now);
                    Aim candidate=ballAim(ball);
                    if(candidate!=null)value-=Math.min(80,candidate.gap*2.5);
                    if(ball.id==targetId)value+=30;
                    if(value>score){score=value;best=ball;}
                }
                Aim aimBall=ballAim(best);
                if(fresh&&best!=null)foundAny=true;
                boolean estimated=false;
                if(aimBall!=null){
                    double a=Math.toRadians(h),d=aimBall.gap+CENTER_TO_ROLLERS_IN;
                    rangeX=x+d*Math.cos(a)-aimBall.left*Math.sin(a);
                    rangeY=y+d*Math.sin(a)+aimBall.left*Math.cos(a);
                    rangeId=best.id;rangeTime=now;
                }else if(best!=null&&best.id==rangeId&&now-rangeTime<1.2&&best.r.y+best.r.height>=470){
                    double a=Math.toRadians(h),dx=rangeX-x,dy=rangeY-y;
                    double gap=dx*Math.cos(a)+dy*Math.sin(a)-CENTER_TO_ROLLERS_IN;
                    if(gap>=0&&gap<10){
                        estimated=true;
                        aimBall=new Aim(gap+CENTER_TO_ROLLERS_IN,dy*Math.cos(a)-dx*Math.sin(a),Double.NaN);
                    }
                }
                if(aimBall!=null)telemetry.addData("A1 ball",aimBall.label());
                int adjusted=fresh?f.gardenBlock:-1;
                Patch patch=fresh?f.rawPatch:null;
                if(fresh&&adjusted>=GARDEN_BLOCK_PERCENT&&best!=null&&
                        Math.abs(omega)*(System.nanoTime()-f.captured)*1e-9<3.0&&Math.abs(velocity)<10&&
                        (System.nanoTime()-f.captured)<200000000L)
                    {patch=new Patch();adjusted=gardenScore(f.gardenGrid,best,x,y,h,patch);}
                boolean wallMode=fresh&&adjusted<GARDEN_BLOCK_PERCENT&&f.gardenBlock>=GARDEN_BLOCK_PERCENT;
                boolean clearView=fresh&&adjusted<GARDEN_BLOCK_PERCENT;
                boolean eligible=fresh&&advancing&&!pushing&&!creep&&!dwell&&
                        gate.streak>=gate.needed&&velocity>0&&velocity<=8&&Math.abs(omega)<10&&
                        WALL-Math.max(Math.abs(x),Math.abs(y))-extent(h)>3;
                boolean checking=evidence.recheck(fresh?f.number:-1,now,
                        fresh?(System.nanoTime()-f.captured)*1e-9:1,patch,clearView,eligible);
                if(checking){
                    // No turn, no pickup push, and no bypass of motion guards.
                    boolean slow=drive(.10,0);
                    if(slow){
                        state="A1 - RECHECK EDGE";gardenView="EDGE RECHECK";
                        lastBlock=patch.label();pickupNote=lastBlock;vision.block=patch;
                        finalRaw=f.gardenBlock;finalFiltered=adjusted;finalVisible=f.balls.size();
                        telemetry.addData("A1 obstacle",lastBlock);report(x,y);sleep(10);continue;
                    }
                    evidence.latched=true;
                }
                boolean confirmed=gate.accept(fresh?f.number:-1,clearView,wallMode);
                if(!confirmed){robot.stopDrive();wheels.armed=false;}
                if(fresh&&!clearView&&patch!=null){
                    lastBlock=patch.label();vision.block=patch;
                }else if(vision!=null)vision.block=null;
                telemetry.addData("A1 clear frames",gate.streak+" / "+gate.needed);
                telemetry.addData("A1 last blocked patch",lastBlock);
                gardenView=!fresh?"STALE":!clearView?"BLOCKED "+patch.reason():wallMode?"MAPPED WALL + POLLEN":"CLEAR";
                finalRaw=fresh?f.gardenBlock:-1;finalFiltered=adjusted;finalVisible=fresh?f.balls.size():-1;
                if(!clearView||!closeCapture(best)){
                    closeFrames=0;closeId=-1;
                }else if(closeFrame!=f.number){
                    closeFrames=best.id==closeId?closeFrames+1:1;
                    closeFrame=f.number;closeId=best.id;
                }
                pickupNote=best==null?"No target":aimBall==null?"Partial target":aimBall.label();
                telemetry.addData("A1 approach","%d runs / %.1f in",searchPasses,searchInches);
                telemetry.addData("A1 view",gardenView);
                telemetry.addData("A1 raw / filtered","%d / %d",fresh?f.gardenBlock:-1,adjusted);
                if(!clearView){rangeTime=-10;lastClose=-10;pickupNote=fresh?lastBlock:"Waiting for fresh frame";}
                double cm=sensor.getDistance(DistanceUnit.CM);
                int r=sensor.red(),g=sensor.green(),b=sensor.blue();
                boolean yellow=r>b*1.35&&g>b*1.25&&r+g>=20;
                boolean settlingBall=creep&&dwell&&creepStopped>=0&&now-creepStopped<.35;
                counter.update(cm,threshold,now,yellow,f,fresh&&!settlingBall,(advancing||pushing&&!dwell||settlingBall)&&clearView,x,y,h);
                int old=count;count=counter.total();
                telemetry.addData("Garden obstacle score",fresh?f.gardenBlock+"%":"STALE OR MISSING");
                telemetry.addData("Garden retries",gardenRetries);
                telemetry.addData("Pickup evidence",counter.lastEvidence);
                telemetry.addData("Sensor / camera / fused","%d / %d / %d",counter.sensorOnly,counter.cameraOnly,counter.fused);
                if(count!=old){
                    wheels.armed=false;creep=false;rangeTime=-10;lastClose=-10;foundAny=true;searching=false;alignSince=-1;closeFrames=0;
                    robot.stopDrive();advancing=false;pushing=false;pressedAt=-1;
                    lastMotion=now;targetId=-1;seen=false;lostSince=-1;
                    if(count>=GARDEN_TARGET_COUNT){
                        gardenResult="Four estimated";state="A1 - SECURE FOUR";report(x,y);
                        while(active()&&match.seconds()<Math.min(deadline,now+.30))sleep(12);
                        return true;
                    }
                    after=System.nanoTime();gate.reset();continue;
                }
                if(!confirmed){
                    // An interrupted scoop never restarts its distance allowance.
                    if(pushing)dwell=true;
                    if(creep&&creepStopped<0){creepStopped=now;creepReason="View interrupted";}
                    robot.stopDrive();advancing=false;
                    if(waitSince<0)waitSince=now;
                    state=!fresh?"A1 - WAIT FRESH CAMERA":!clearView?"A1 - POSSIBLE OBSTACLE":"A1 - CONFIRM CLEAR";
                    report(x,y);
                    if(searching)approachLog=state+" / "+gardenView;
                    // Wait stopped until confirmed or the existing collection deadline.
                    sleep(15);continue;
                }
                if(waitSince>=0){
                    double paused=now-waitSince;
                    if(searching)stepStart+=paused;
                    if(alignSince>=0)alignSince+=paused;
                    lastMotion+=paused;waitSince=-1;lostSince=-1;
                }
                if(Math.hypot(x-px,y-py)>=.4){alignSince=-1;lastMotion=now;px=x;py=y;}
                if(searching){
                    double remaining=approachRoom(side,x);
                    searchInches=Math.hypot(x-stepX,y-stepY);
                    telemetry.addData("A1 center to end wall (in)","%.2f",WALL-side*x);
                    telemetry.addData("A1 remaining to camera handoff","%.2f",remaining);
                    // Close or wall-adjacent targets take priority even before the waypoint.
                    entryTravel=searchInches;
                    boolean closeImage=best!=null&&(best.r.y+best.r.height>=365||
                            (aimBall==null&&best.r.y+best.r.height>=310));
                    if(readyForScoopAim(remaining,closeImage,aimBall==null?Double.NaN:aimBall.gap,wallMode)){
                        approachLog=remaining<=.60?"Reached measured handoff":"Close target - visual steering";
                        robot.stopDrive();advancing=false;searching=false;
                        state="A1 - CAMERA HANDOFF";lastMotion=now;lostSince=-1;
                        after=System.nanoTime();gate.reset();report(x,y);sleep(20);continue;
                    }
                    if(side*x<19||side*y<48||side*y>59||Math.abs(wrap(h-rowHeading))>35)
                        return holdGarden("Outside measured A1 approach lane");
                    if(now-stepStart>6.0||now-lastMotion>1.25)
                        return holdGarden("A1 progress timeout / "+approachLog);
                    double offset=clip((54.5-side*y)*4,10);
                    double aim=gardenLimitHeading(wrap(rowHeading+offset),rowHeading);
                    if(!returnSweepFits(x,y,h,aim))return holdGarden("A1 turn clearance");
                    double err=wrap(aim-h);
                    double p=approachPower(err,speedLimit(remaining,DECEL)/TOP_SPEED);
                    double steer=approachSteer(err);
                    if(wallMode&&p>0)p=Math.min(p,.16);
                    if(GENTLE_WALL_PICKUP&&WALL-Math.max(Math.abs(x),Math.abs(y))-extent(h)<=3&&p>0){
                        double k=Math.min(1,WALL_CREEP_POWER/(Math.abs(p)+Math.abs(steer)));
                        p*=k;steer*=k;
                    }
                    if(!freshNavFrame(f)||!clearView){
                        robot.stopDrive();advancing=false;gate.reset();continue;
                    }
                    state="A1 - MEASURED APPROACH";searchPasses=1;
                    boolean ok=drive(p,TURN_COMMAND_SIGN*steer);
                    entryCommands++;if(!ok)entryRefused++;
                    approachLog=ok?String.format(Locale.US,"%s p%.2f err%.1f moved%.1f",p>0?"DRIVE":"TURN",p,err,searchInches)
                            :"REFUSED "+mapWarning;
                    pickupNote=approachLog;
                    telemetry.addData("A1 control",approachLog);
                    advancing=ok&&p>0;
                    report(side*HANDOFF_X,side*54.5);sleep(15);continue;
                }
                double angle=best==null?0:gardenCameraAngle(best);
                if(estimated)angle=.5*(angle+aimBall.bearing);
                boolean sideTarget=best!=null&&wrap(h+angle-rowHeading)>7;
                double tolerance=sideTarget?6:10;
                // A distant ball can be tracked while closing the gap.
                if(aimBall!=null&&aimBall.gap>6)tolerance=12;
                telemetry.addData("A1 target",best==null?"SEARCH":sideTarget?"SIDE ROW":"INFIELD");
                if(best!=null){if(lostSince>=0)lastMotion=now;seen=true;lostSince=-1;}
                else if(lostSince<0)lostSince=now;
                double bottom=best==null?0:best.r.y+best.r.height;
                telemetry.addData("Pollen / bearing","%d / %.1f deg",f.balls.size(),angle);
                double traveled=Math.hypot(x-pushX,y-pushY);
                double wallGap=WALL-Math.max(Math.abs(x),Math.abs(y))-extent(h);
                double sideGap=WALL-side*y-WIDTH/2,frontGap=WALL-side*x-LENGTH/2;
                double rowError=wrap(h-rowHeading);
                boolean wallZone=sideGap<=5||frontGap<=12;
                telemetry.addData("Est side / front / yaw","%.2f / %.2f / %.1f",sideGap,frontGap,rowError);
                telemetry.addData("A1 wall clearance estimate","%.2f in",wallGap);
                double opticalOffset=wrap(h+angle-rowHeading);
                double desiredOffset=wallZone?wallAimOffset(sideGap,frontGap,opticalOffset):opticalOffset;
                double allowedAim=gardenLimitHeading(wrap(rowHeading+desiredOffset),rowHeading);
                boolean limited=best!=null&&Math.abs(angle)>tolerance&&
                        Math.abs(wrap(allowedAim-h))<2;
                if(!pushing&&best!=null&&alignSince<0)alignSince=now;
                if(limited)pickupNote+=" TURN LIMITED";
                boolean retry=now-lastMotion>=GARDEN_RETRY_STALL_SEC&&advancing;
                if(!pushing&&best!=null){
                    if(bottom>=415&&Math.abs(angle)<=5&&advancing&&
                            (aimBall==null||aimBall.gap<=7)){
                        lastClose=now;lastCloseH=h;lastCloseId=best.id;
                        lastCloseX=x;lastCloseY=y;
                    }else if(best.id!=lastCloseId||Math.abs(angle)>7)lastClose=-10;
                }
                if(!pushing&&best==null&&!retry&&advancing&&now-lastClose<.22&&
                        Math.abs(wrap(h-lastCloseH))<=3&&Math.hypot(x-lastCloseX,y-lastCloseY)<1.2){
                    // One short encoder-limited continuation, no repeated blind feed.
                    pushing=true;dwell=false;shortScoop=false;pushHeading=lastCloseH;
                    targetId=lastCloseId;pushX=x;pushY=y;pressedAt=now;lastClose=-10;
                }
                if(pushing&&creep){
                    if(traveled>=creepMark+.08){creepMark=traveled;creepTime=now;}
                    String reason=creepStop(traveled,now-pressedAt,now-creepTime,wrap(h-pushHeading),
                            best!=null&&best.id==targetId&&Math.abs(angle)<=12);
                    if(!reason.isEmpty()&&creepStopped<0){creepStopped=now;creepReason=reason;}
                    if(creepStopped>=0){
                        wheels.armed=false;robot.stopDrive();advancing=false;dwell=true;
                        state="A1 - INTAKE ONLY";pickupNote=creepReason;
                        if(now-creepStopped<.35){report(x,y);sleep(12);continue;}
                        retry=true;
                    }
                }else if(pushing){
                    // A close centered target may disappear below the lens.
                    // Never extend the original travel or time budget on a new frame.
                    if(dwell||(best!=null&&best.id!=targetId)||(shortScoop&&(traveled>=1.25||now-pressedAt>=.40||
                            best==null||best.id!=targetId||!closeCapture(best)))||(!shortScoop&&best!=null&&best.id==targetId&&sideTarget&&Math.abs(angle)>8)||traveled>=SCOOP_PUSH_IN||now-pressedAt>=.55||
                       (best!=null&&best.id==targetId&&Math.abs(angle)>13)){
                        robot.stopDrive();advancing=false;dwell=true;
                        wheels.armed=false;
                        if(now-pressedAt<.65){state="A1 - INTAKE DWELL";report(x,y);sleep(15);continue;}
                        retry=true;
                    }
                }else if(best==null){
                    wheels.armed=false;
                    double age=now-lostSince;
                    robot.stopDrive();advancing=false;
                    double scanTime=1.65;
                    if(age<scanTime){
                        double offset=age<scanTime*.60?32:12;
                        double aim=gardenLimitHeading(wrap(rowHeading+offset),rowHeading);
                        double e=wrap(aim-h);
                        state="A1 - LOOK ALONG POLLEN ROW";
                        if(Math.abs(e)>3&&freshNavFrame(f)&&returnSweepFits(x,y,h,aim))
                            drive(0,TURN_COMMAND_SIGN*clip(e*.022,.22));
                        report(x,y);sleep(15);continue;
                    }
                    if(!seen&&count==0&&!foundAny)
                        return holdGarden("No pollen at measured handoff - check camera view");
                    retry=true;
                }
                if(!pushing&&best!=null){
                    boolean inReach=aimBall==null||aimBall.gap<=2.75;
                    boolean capture=inReach&&closeFrames>=2&&closeCapture(best)&&Math.abs(angle)<=10;
                    if(alignmentTimeout(now,alignSince,limited&&!capture))retry=true;
                    if(retry)pickupNote=limited?"Turn blocked - retreat":"No approach progress";
                    targetId=best.id;
                    boolean gentle=wallPickupReady(wallGap,angle,aimBall==null?Double.NaN:aimBall.gap,
                            closeFrames>=2&&closeCapture(best));
                    if(gentle&&!retry&&frontGap<=5&&Math.abs(rowError)>3){
                        wheels.armed=false;robot.stopDrive();advancing=false;
                        if(returnSweepFits(x,y,h,rowHeading)&&freshNavFrame(f)){
                            state="A1 - SQUARE TO END WALL";
                            drive(0,TURN_COMMAND_SIGN*clip(-rowError*.028,.15));
                            report(x,y);sleep(12);continue;
                        }
                        retry=true;
                    }
                    if(gentle&&!retry&&(Math.abs(velocity)>1.5||Math.abs(omega)>7)){
                        wheels.armed=false;
                        robot.stopDrive();advancing=false;state="A1 - SETTLE BEFORE CREEP";
                        report(x,y);sleep(12);continue;
                    }
                    if((gentle||(inReach&&(capture||((aimBall!=null||bottom>=430)&&Math.abs(angle)<=(sideTarget?5:7)))))&&!retry){
                        creep=gentle;creepMark=0;creepTime=now;creepStopped=-1;creepReason="";
                        shortScoop=capture&&Math.abs(angle)>(sideTarget?5:7);
                        pushing=true;dwell=false;pressedAt=now;pushX=x;pushY=y;pushHeading=h;traveled=0;
                    }
                }
                if(retry){
                    wheels.armed=false;robot.stopDrive();advancing=false;pushing=false;creep=false;
                    if(gardenRetries>=GARDEN_RETRY_LIMIT||gardenConsecutiveNoMove>=3)
                        return holdGarden("Garden retry limit");
                    if(deadline-now<.45)break;
                    failedId=targetId;avoidUntil=now+2;targetId=-1;
                    boolean moved=retryGardenPickup(rowHeading,deadline,++gardenRetries);
                    gardenConsecutiveNoMove=moved?0:gardenConsecutiveNoMove+1;
                    if(!moved&&gardenConsecutiveNoMove>=3)return holdGarden("No retreat progress");
                    rangeTime=-10;lastClose=-10;alignSince=-1;closeFrames=0;shortScoop=false;after=System.nanoTime();gate.reset();lastMotion=match.seconds();px=x;py=y;
                    lostSince=-1;waitSince=-1;seen=false;continue;
                }
                // Turn first when pollen is outside the opening. Never keep
                // driving parallel to the wall with a target beside the wheels.
                double desired=pushing?pushHeading:allowedAim;
                double err=wrap(desired-h);
                double p=pushing?Math.min(SCOOP_POWER,speedLimit(SCOOP_PUSH_IN-traveled,DECEL)/TOP_SPEED)
                        :Math.abs(angle)>tolerance?0:bottom>=310?.20:.32;
                if(pushing&&shortScoop)p=Math.min(.15,speedLimit(1.25-traveled,DECEL)/TOP_SPEED);
                if(!pushing&&p>0&&aimBall!=null){
                    p=Math.min(.27,.15+.012*Math.max(0,aimBall.gap-3));
                    if(Math.abs(angle)>6)p=Math.min(p,.17);
                }
                if(!pushing&&aimBall!=null&&aimBall.gap>6&&Math.abs(angle)>tolerance&&
                        Math.abs(angle)<=16&&Math.abs(err)>2&&!limited){
                    p=.15;
                    err=clip(err,4.0);
                }
                if(sideTarget&&!pushing)p=Math.min(p,.22);
                if(wallMode)p=Math.min(p,.16);
                if(!freshNavFrame(f)){wheels.armed=false;robot.stopDrive();advancing=false;gate.reset();continue;}
                state=pushing?(shortScoop?"A1 - CLOSE SCOOP":"A1 - SHORT PICKUP PUSH"):p==0?"A1 - CENTER POLLEN":"A1 - TRACK POLLEN";
                double steer=TURN_COMMAND_SIGN*clip(err*.024,wallMode?.12:(pushing?.07:.22));
                if(GENTLE_WALL_PICKUP&&wallGap<=3&&p>0){
                    // Limit each wheel, including the steering contribution.
                    double k=Math.min(1,WALL_CREEP_POWER/(Math.abs(p)+Math.abs(steer)));
                    p*=k;steer*=k;
                }
                if(creep){
                    state="A1 - WHEEL WATCH";
                    steer=TURN_COMMAND_SIGN*clip(wrap(pushHeading-h)*.012,.02);
                    p=Math.min(WALL_CREEP_POWER-Math.abs(steer),speedLimit(WALL_CREEP_IN-traveled,DECEL)/TOP_SPEED);
                    steer=clip(steer,p*.25);
                }
                boolean accepted=drive(p,steer);
                if(accepted&&(wallZone||creep)&&p-Math.abs(steer)>.045)
                    wheels.start(this.l,this.r,now);
                else wheels.armed=false;
                if(creep&&!accepted){creepStopped=now;creepReason="Map or braking limit";}
                advancing=accepted&&p>0;
                if(!accepted){robot.stopDrive();pickupNote="DRIVE REJECTED "+mapWarning;}
                report(x,y);sleep(15);
            }
            if(waitSince>=0)return holdGarden("A1 cutoff / "+gardenView+" / "+lastBlock);
            gardenResult="Pickup deadline";showPickup(gardenResult+" / "+state);return false;
        }finally{robot.stopDrive();robot.setIntake(0);updatePose();}
    }
    String disarmReason(boolean calibrated,boolean cameraReady,boolean allowSolo){
        if(partnerPlan==PartnerPlan.C6_RESERVED)return "Partner reserved C6";
        if(partnerPlan==PartnerPlan.UNKNOWN)return "Select a partner plan";
        if(!visionRoute&&(!allowSolo||partnerPlan!=PartnerPlan.CLEAR_COORDINATED))
            return "A disabled or field not isolated";
        if(!calibrated)return "C6 route not calibrated";
        if(visionRoute&&!cameraReady)return "Calibrate camera and verify fresh frames";
        return "";
    }
    String initCheck(){
        return disarmReason(C6_ROUTE_CALIBRATED,VISION_NAV_CALIBRATED&&portal!=null&&
                vision!=null&&freshNavFrame(vision.frame),ALLOW_MAP_ONLY_TEST);
    }
    void restrictMission(String why){
        if(partnerPlan==PartnerPlan.A1_GARDEN_RESERVED||partnerPlan==PartnerPlan.B1_RESERVED){
            c6Armed=false;park=false;initNotice="Garden approach reserved - preload only";
        }else if(c6Armed&&!why.isEmpty()){
            c6Armed=false;park=false;initNotice=why+" - garden only";
        }
        if(!initNotice.isEmpty())mapWarning=initNotice;
    }
    void cameraTimes(Frame f){
        if(f==null||f.number<=0){telemetry.addLine("No camera timestamp");return;}
        long now=System.nanoTime();
        telemetry.addData("Frame age / capture to publish (ms)","%.1f / %.1f",
                (now-f.captured)*1e-6,(f.updated-f.captured)*1e-6);
        telemetry.addData("Fresh timestamp",freshNavFrame(f));
    }
    enum Decision { SHOOT_AND_PARK, SHOOT_ONLY, PARK_ONLY, STOP }
    // Optional team estimates, in expected incremental points, including
    // probability of success. Negative = unknown. No game scores assumed.
    static final double EXPECTED_PARK=-1, EXPECTED_PER_PASSAGE=-1;
    static final double FIRST_PASS_SEC=.62, NEXT_PASS_SEC=.63;
    double requiredParkSeconds(){
        ParkTile tile=reserved(preferredPark)?
                (preferredPark==ParkTile.A5?ParkTile.A4:ParkTile.A5):preferredPark;
        return parkReserve(tile)+PARK_GUARD_SEC;
    }
    int fitsShots(double seconds,int goal){
        double spare=seconds-FIRST_PASS_SEC-FINAL_CLEAR_SEC;
        return spare<0?0:Math.min(goal,1+(int)(spare/NEXT_PASS_SEC));
    }
    Decision decide(double left,boolean exit,int goal,double parkValue,double passageValue){
        int shots=fitsShots(left,goal);
        if(!exit||left<requiredParkSeconds())return shots>0?Decision.SHOOT_ONLY:Decision.STOP;
        int withPark=fitsShots(left-requiredParkSeconds(),goal);
        if(parkValue>=0&&passageValue>=0&&
                (shots-withPark)*passageValue>parkValue)return Decision.SHOOT_ONLY;
        // With no calibrated scoring estimates, prefer a reachable park.
        return withPark>0?Decision.SHOOT_AND_PARK:Decision.PARK_ONLY;
    }
    int targetForPickup(){return Math.max(0,Math.min(SECOND_TARGET_COUNT,count));}
    void finishMission(){
        secondTarget=targetForPickup();
        boolean exit=hasParkingExit();
        Decision choice=decide(PARK_END-match.seconds(),exit,secondTarget,
                EXPECTED_PARK,EXPECTED_PER_PASSAGE);
        endgame=choice.toString();
        boolean wantPark=choice==Decision.PARK_ONLY||choice==Decision.SHOOT_AND_PARK;
        parkFeedCutoff=PARK_END-(wantPark?requiredParkSeconds():0)-FINAL_CLEAR_SEC;
        if(choice==Decision.SHOOT_ONLY||choice==Decision.SHOOT_AND_PARK){
            state="C6 - SECOND LAUNCH";
            boolean launched=launchPreloads(sensor,DEFAULT_THRESHOLD_CM,false);
            secondLaunchCount=lastLaunchCount;c6Done=match.seconds();
            secondResult=(launched?"Confirmed ":"Partial ")+secondLaunchCount+" / "+secondTarget+" "+lastLaunchReason;
        }else secondResult="Skipped - "+endgame;
        robot.stopAll();retractIfPresent();
        if(!active()||shotPoseLost){state="STOPPED - C6 LAUNCH OR POSE FAULT";return;}
        if(!wantPark){state="DONE - HOLD C6";parkStatus="Skipped - "+endgame;return;}
        if(PARK_END-match.seconds()<requiredParkSeconds()-PARK_GUARD_SEC){
            state="DONE - HOLD C6";parkStatus="Insufficient time to finish";return;
        }
        parkAfterLaunch();
    }
    @Override public void runOpMode(){robot.init(hardwareMap);robot.stopAll();mount=defaults();try{
        alliance=selectedAlliance();top=alliance==1;
        sensor=hardwareMap.get(RevColorSensorV3.class,"pollenSensor");
        // Start camera during INIT; camera failure does not prevent coordinate navigation.
        try {vision=new Vision();portal=new VisionPortal.Builder()
            .setCamera(hardwareMap.get(WebcamName.class,"Webcam 1"))
            .setCameraResolution(new Size(640,480)).addProcessor(vision).build();
            telemetry.addLine("Camera initialized; check live preview.");
        }catch(RuntimeException ex){telemetry.addData("Camera unavailable",ex.getMessage());}
        telemetry.addData("Alliance",alliance==0?"RED":"BLUE");
        boolean prevLeft=false,prevRight=false;
        while(!isStarted()&&!isStopRequested()){
            if(gamepad1.left_bumper)preferredPark=ParkTile.A5;
            if(gamepad1.right_bumper)preferredPark=ParkTile.A4;
            if(gamepad1.dpad_up)top=true;
            if(gamepad1.dpad_down)top=false;
            if(gamepad1.dpad_left&&!prevLeft)
                partnerPlan=PartnerPlan.values()[(partnerPlan.ordinal()+PartnerPlan.values().length-1)%PartnerPlan.values().length];
            if(gamepad1.dpad_right&&!prevRight)
                partnerPlan=PartnerPlan.values()[(partnerPlan.ordinal()+1)%PartnerPlan.values().length];
            prevLeft=gamepad1.dpad_left;prevRight=gamepad1.dpad_right;
            if(gamepad1.x){park=true;c6Armed=false;}
            if(gamepad1.b){park=false;c6Armed=false;}
            if(gamepad1.y){park=false;c6Armed=true;visionRoute=true;}
            // A is explicitly for isolated, map-only physical testing.
            if(gamepad1.a){park=false;c6Armed=true;visionRoute=false;}
            telemetry.addData("Alliance",alliance==0?"RED":"BLUE");
            telemetry.addData("D-pad up/down",top?"TOP":"BOTTOM");
            telemetry.addData("D-pad left/right - partner",partnerPlan);
            telemetry.addData("After C6: LB A5 / RB A4",preferredPark+" preferred, other if open");
            telemetry.addData("X park / B garden / Y vision / A map test",
                park?"PARK AFTER COLLECTION":c6Armed?(visionRoute?"VISION C6 ARMED":"MAP-ONLY SOLO TEST"):"GARDEN ONLY");
            telemetry.addData("C corridor calibrated",C_CORRIDOR_CALIBRATED&&corridorWidthValid(C_CLEAR_WIDTH_IN));
            telemetry.addData("Vision calibration",VISION_NAV_CALIBRATED);
            telemetry.addData("C transit",SMOOTH_TRANSIT&&C_CORRIDOR_CALIBRATED&&corridorWidthValid(C_CLEAR_WIDTH_IN)?"Continuous if path fits":"Standard planner");
            if(c6Armed)telemetry.addLine("Keep reverse garden exit clear. Intake camera faces away.");
            telemetry.addData("Estimated C width", "%.2f in",C_CLEAR_WIDTH_IN);
            Frame v=vision==null?null:vision.frame;
            calibrateA1(v);cameraTimes(v);
            if(partnerPlan==PartnerPlan.A1_GARDEN_RESERVED||partnerPlan==PartnerPlan.B1_RESERVED)
                telemetry.addLine("GARDEN RESERVED - PRELOAD ONLY");
            else if(c6Armed&&!initCheck().isEmpty())
                telemetry.addData("Garden only",initCheck());
            telemetry.addData("C width must exceed","%.3f in",minimumCWidth());
            telemetry.addData("A1 patch score / review",v==null?"NO FRAME":v.gardenBlock+"% / "+GARDEN_BLOCK_PERCENT+"%");
            telemetry.addData("Vision floor observation",v==null?"NO FRAME":v.nav.label());
            telemetry.addData("A1 first pollen / center handoff from end (in)","%.1f / %.1f",FIRST_POLLEN_FROM_END_IN,WALL-HANDOFF_X);
            telemetry.addData("Straight B1/A1 pass",STRAIGHT_A1_PASS);
            telemetry.addData("V50 targets","3 preload / corner scoop 4 / launch counted load / park if time");
            telemetry.addData("Corner scoop / lane side gap (in)",CORNER_SCOOP+" / "+String.format(Locale.US,"%.2f",CORNER_SIDE_GAP));
            telemetry.addData("Corner lane X / turn point X (in)","%.2f / %.2f",CORNER_LANE_X,CORNER_TURN_X);
            telemetry.addLine("Agree on partner plan. A is locked by default.");
            if(visionRoute&&c6Armed&&!VISION_NAV_CALIBRATED)telemetry.addLine("Y route blocked until Vision nav calibrated.");
            telemetry.update();sleep(20);
        }
        if(isStopRequested())return;
        // Missing C6 prerequisites should not cancel the preload.
        restrictMission(initCheck());
        match=new ElapsedTime();
        robot.setLauncherVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
        initPose();configureFieldMap(C_CORRIDOR_CALIBRATED,C_CLEAR_WIDTH_IN);setupSecondPose();
        state="LAUNCH POSITION";
        if(!leaveStartWall())return;
        updatePose();launchX=x;launchY=y;launchH=h;launchPoseSaved=true;
        state="FIRST LAUNCH";
        if(!launchPreloads(sensor,DEFAULT_THRESHOLD_CM,true))failure="First launch not confirmed; continuing if time remains";
        firstLaunchCount=lastLaunchCount;firstDone=match.seconds();
        if(!active())return;
        updatePose();
        if(partnerPlan==PartnerPlan.A1_GARDEN_RESERVED||partnerPlan==PartnerPlan.B1_RESERVED){
            state="DONE - PRELOAD ONLY, PARTNER GARDEN";return;
        }
        double rowHeading=side<0?180:0;
        double cornerHeading=side*90; // intake toward the garden wall
        if(!(CORNER_SCOOP?approachCorner(cornerHeading):approachGarden(rowHeading))){
            state="GARDEN APPROACH FAILED";
            if(failure.isEmpty())failure="No safe garden approach from measured pose";
            return;
        }
        state="COLLECT FOUR";gardenReached=match.seconds();
        boolean full=CORNER_SCOOP?cornerGarden(cornerHeading):
                STRAIGHT_A1_PASS?straightGarden(rowHeading):collectRow(rowHeading);
        if(gardenHold){state="STOPPED - "+gardenResult;return;}
        if(!active())return;
        if(!full)mapWarning="Garden incomplete: "+count+" / "+GARDEN_TARGET_COUNT+" counted";
        robot.setIntake(0);
        state="GARDEN - COLLECTION COMPLETE";gardenDone=match.seconds();
        if(park){
            if(!clearGardenForTurn()||!go(side*LANE_X,side*ROW))return;
            if(parkRobot())state="DONE - PARK TARGET";
            return;
        }
        // PHASE 3: C6 cross-field route (RED) / mirrored BLUE route.
        // Never feed while translating. Flywheel pre-spins during transit.
        if(!c6Armed){state="DONE - GARDEN ONLY (C6 NOT ARMED)";return;}
        String why=initCheck();
        if(!why.isEmpty()){state="DONE - GARDEN ONLY";initNotice=why;return;}
        if(count==0){state="STOPPED - NO GARDEN PICKUP COUNTED";return;}
        state="C6 - PLAN ROUTE";
        robot.setFeeder(0);robot.setIntake(0);
        robot.setLauncherVelocity(TARGET_RPM*TICKS_PER_REV/60.0);
        c6Transit=true;
        if(!finishAtSecondShootingPose())return;
        c6Reached=match.seconds();

        telemetry.addData("Garden to C6","%.2f sec",c6Reached-gardenDone);telemetry.update();
        // PHASE 4. Count-limited second launch or parking, according to the time budget.
        finishMission();
    }finally{
        robot.stopAll();try{
        if(match!=null&&valid&&!state.startsWith("DONE")){
            if(isStopRequested())failure="Driver stop";
            else if(match.seconds()>=29)failure="Match deadline";
        }
        telemetry.addData("Final state",state);telemetry.addData("Map warning",mapWarning);
        telemetry.addData("Partner plan",partnerPlan);telemetry.addData("C6 route",selectedRoute);
        telemetry.addData("Mission restriction",initNotice);telemetry.addData("Late decision",endgame);
        telemetry.addData("Vision decision",visionDecision);
        telemetry.addData("Second launch",secondResult);
        telemetry.addData("Phase 5 parking",parkStatus);
        if(match!=null){
            telemetry.addData("Total to stop (s)","%.2f",match.seconds());
            telemetry.addData("Phase 3 exit / travel",exitStyle+" / "+crossStyle);
            if(c6Reached>=0&&gardenDone>=0){
                double elapsed=c6Reached-gardenDone;
                telemetry.addData("Garden to C6 (s)","%.2f (goal %.1f)",elapsed,TRANSIT_GOAL_SEC);
                if(exitEnd>=0)telemetry.addData("Garden exit (s)","%.2f",exitEnd-gardenDone);
                if(entryEnd>=0&&cruiseEnd>=0)telemetry.addData("Merge / straight / finish (s)",
                        "%.2f / %.2f / %.2f",entryEnd-exitEnd,cruiseEnd-entryEnd,c6Reached-cruiseEnd);
            }
            telemetry.addData("First / garden arrival / pickup (s)","%.2f / %.2f / %.2f",firstDone,gardenReached,gardenDone);
            telemetry.addData("C6 arrival / shot end / parked (s)","%.2f / %.2f / %.2f",c6Reached,c6Done,parkReached);
        }
        telemetry.addData("Result",failure.isEmpty()?(state.startsWith("DONE")?"Completed":"Stopped"):failure);
        telemetry.addData("First launch passages",firstLaunchCount);
        telemetry.addData("Garden estimate",count+" / "+GARDEN_TARGET_COUNT);
        telemetry.addData("A1 last blocked patch",lastBlock);telemetry.addData("A1 entry",approachLog);
        telemetry.addData("A1 inches / commands / refused","%.1f / %d / %d",entryTravel,entryCommands,entryRefused);
        telemetry.addData("A1 wheel stop",lastWheelStop);telemetry.addData("A1 last action",lastGardenAction);telemetry.addData("A1 control",pickupNote);
        telemetry.addData("A1 raw / filtered / visible","%d / %d / %d",finalRaw,finalFiltered,finalVisible);
        telemetry.addData("A1 approach runs / inches","%d / %.1f",searchPasses,searchInches);
        telemetry.addData("Garden recovery attempts",gardenRetries);telemetry.addData("A1 outcome",gardenResult);telemetry.addData("Last A1 view",gardenView);
        telemetry.addData("Second launch passages",secondLaunchCount+" / "+secondTarget);
        if(launchPoseSaved)telemetry.addData("First shooting pose","%.2f %.2f %.1f",launchX,launchY,launchH);
        if(secondPoseSet&&!parkingNow){
            telemetry.addData("Second target X/Y/heading","%.2f %.2f %.1f",secondX,secondY,secondH);
            telemetry.addData("Second target error inches","%.2f",Math.hypot(x-secondX,y-secondY));
            telemetry.addData("Second heading error","%.2f",wrap(secondH-returnHeading()));
        }
        telemetry.addData("Final pose","%.2f %.2f %.1f",x,y,wrap(-90-h));telemetry.update();
        // Keep the failure visible until STOP or the autonomous deadline. Motors are off.
        while(match!=null && opModeIsActive() && match.seconds()<29){idle();sleep(50);}
        }finally{if(portal!=null)portal.close();if(vision!=null)vision.release();}
    }}
    // PHASE 3: MAP + CAMERA ROUTE PLANNING
    static final double FINAL_POSITION_TOL=1.50, FINAL_HEADING_TOL=2.0;
    static final double RETURN_DRIVE_END=22.0, RETURN_ALIGN_END=23.0;
    double returnHeading(){return wrap(startH+YAW_SIGN*wrap(lastYaw-startYaw));}

    // For a square chassis, max projected extent occurs at 45+90*k.
    boolean returnSweepFits(double px,double py,double from,double to){
        double end=from+wrap(to-from);
        if(!navFits(px,py,from)||!navFits(px,py,end))return false;
        double lo=Math.min(from,end),hi=Math.max(from,end);
        for(double a=45+90*Math.ceil((lo-45)/90);a<=hi;a+=90)
            if(!navFits(px,py,a))return false;
        return true;
    }
    boolean returnSegmentFits(double px,double py,double tx,double ty,double heading){
        if(!navFits(px,py,heading)||!navFits(tx,ty,heading))return false;
        double e=extent(heading);
        for(FieldBox o:fieldObstacles)if(o.intersects(px,py,tx,ty,e))return false;
        return true;
    }
    boolean returnLineFits(double tx,double ty,double heading){return returnSegmentFits(x,y,tx,ty,heading);}

    static final class ReturnLeg{
        final double tx,ty,heading,distance,score;
        final boolean reverse;
        ReturnLeg(double x,double y,double h,boolean r,double d,double s){
            tx=x;ty=y;heading=h;reverse=r;distance=d;score=s;
        }
    }
    static final class RouteNode{
        final int at,from,reverseIndex;final double heading,cost,priority;
        final List<ReturnLeg> legs;
        RouteNode(int a,int f,int r,double h,double c,double priority,List<ReturnLeg> l){
            at=a;from=f;reverseIndex=r;heading=h;cost=c;this.priority=priority;legs=l;
        }
    }
    boolean corridorModeFits(double px,double py,double tx,double ty,RouteMode mode){
        if(mode==RouteMode.PARK)return -side*py>0&&-side*ty>0;
        // Restrict ALL crossings of the middle, not just the final segment.
        if(mode==RouteMode.STAGE)return side*py>SUPPORT_CORNER_Y&&side*ty>SUPPORT_CORNER_Y;
        // A path must stay within the selected corridor for the whole support
        // band. Checking a few points is sufficient for this classification;
        // exact swept-box segment checks still determine obstacle legality.
        double limit=SUPPORT_CORNER_Y+SUPPORT_END_EXTRA_Y;
        double d=Math.hypot(tx-px,ty-py);
        int n=Math.max(1,(int)Math.ceil(d/2));
        for(int i=0;i<=n;i++){
            double f=(double)i/n,yy=py+(ty-py)*f,xx=side*(px+(tx-px)*f);
            if(Math.abs(yy)>limit)continue;
            if(mode==RouteMode.C_DIRECT&&xx>=TILE_IN)return false;
            if(mode==RouteMode.OUTER_AB&&xx<TILE_IN)return false;
        }
        return true;
    }
    ReturnLeg planLeg(double px,double py,double ph,double tx,double ty,boolean reverse,
                      boolean terminal,double goalH,RouteMode mode){
        double d=Math.hypot(tx-px,ty-py);
        if(d<.05||(!corridorModeFits(px,py,tx,ty,mode))||reverse)return null;
        double bearing=Math.toDegrees(Math.atan2(ty-py,tx-px));
        double heading=wrap(bearing+(reverse?180:0));
        if(terminal&&mode!=RouteMode.STAGE&&mode!=RouteMode.PARK&&Math.abs(wrap(heading-goalH))>15)return null;
        if(!returnSweepFits(px,py,ph,heading)||!returnSegmentFits(px,py,tx,ty,heading)||
                (terminal&&!returnSweepFits(tx,ty,heading,goalH)))return null;
        double score=d+.21*Math.abs(wrap(heading-ph))+10;
        if(terminal)score+=.18*Math.abs(wrap(goalH-heading));
        // Reverse is confined to the separate garden clearance controller.
        return new ReturnLeg(tx,ty,heading,reverse,d,score);
    }
    List<ReturnLeg> planPath(RouteMode mode){
        if(mode==RouteMode.C_DIRECT&&!directCorridor)return null;
        double gx=mode==RouteMode.STAGE?stageX:secondX;
        double gy=mode==RouteMode.STAGE?stageY:secondY;
        double gh=mode==RouteMode.STAGE?stageH:secondH;
        double ph=returnHeading();
        if(Math.hypot(x-gx,y-gy)<=FINAL_POSITION_TOL&&returnSweepFits(x,y,ph,gh))return Collections.emptyList();
        if(!navFits(x,y,ph)||!navFits(gx,gy,gh))return null;
        List<double[]> points=new ArrayList<>();
        points.add(new double[]{x,y});points.add(new double[]{gx,gy});
        for(double sx:new double[]{LANE_X,53})
            for(double sy:new double[]{-56.5,-44,0,44,56.5})points.add(new double[]{side*sx,sy});
        for(double sx:new double[]{23,29,35,40,43,48,53})
            for(double sy:new double[]{56.5,57.5,58.5,59.5})points.add(new double[]{side*sx,side*sy});
        // C1/C2 and C5/C6 turning / alignment approaches.
        for(double sx:new double[]{14,14.5,16.5,20,25})
            for(double sy:new double[]{39,44,49,54,56.5})
                for(double sign:new double[]{-1,1})points.add(new double[]{side*sx,sign*sy});
        if(directCorridor)
            for(double sx:new double[]{cLaneCenter(),cLaneCenter()+.2})
                for(double sy:new double[]{-54.67,-45,-39,-38,0,40,41,45,54.67})
                    points.add(new double[]{side*sx,sy});
        // Strip impossible nodes once. Keep the actual pose and destination.
        for(int i=points.size()-1;i>=2;i--){
            double[] q=points.get(i);
            if(!navFits(q[0],q[1],90)&&!navFits(q[0],q[1],0))points.remove(i);
        }
        int n=points.size();double[][][] best=new double[n][n][2];
        for(double[][] row:best)for(double[] cell:row)Arrays.fill(cell,Double.POSITIVE_INFINITY);
        PriorityQueue<RouteNode> queue=new PriorityQueue<>(Comparator.comparingDouble(q->q.priority));
        queue.add(new RouteNode(0,0,-1,ph,0,1.9*Math.hypot(gx-x,gy-y),Collections.emptyList()));
        int expanded=0; long until=System.nanoTime()+230000000L;
        while(!queue.isEmpty()&&expanded<4500&&active()&&match.seconds()<RETURN_DRIVE_END&&System.nanoTime()<until){
            RouteNode cur=queue.poll();if(cur.at==1)return cur.legs;
            if(cur.reverseIndex>=0&&cur.cost>best[cur.at][cur.from][cur.reverseIndex])continue;
            expanded++;double[] src=points.get(cur.at);
            for(int j=1;j<n;j++){
                if(j==cur.at||j==cur.from)continue;
                double[] dst=points.get(j);
                for(int rev=0;rev<1;rev++){
                    ReturnLeg leg=planLeg(src[0],src[1],cur.heading,dst[0],dst[1],rev==1,j==1,gh,mode);
                    if(leg==null)continue;double cost=cur.cost+leg.score;
                    if(cost>=best[j][cur.at][rev])continue;
                    best[j][cur.at][rev]=cost;
                    List<ReturnLeg> path=new ArrayList<>(cur.legs);path.add(leg);
                    queue.add(new RouteNode(j,cur.at,rev,leg.heading,cost,cost+1.9*Math.hypot(gx-dst[0],gy-dst[1]),path));
                }
            }
        }
        return null;
    }

    // No rear observation. Back out slowly only until there is room to
    // turn the camera toward travel. Stay in the coordinated garden strip.
    // Do not drive blind the entire way to C1. Limit time AND encoder travel.
    boolean clearGardenForTurn(){
        if(CORNER_SCOOP)return cornerExit();
        robot.stopDrive();updatePose();
        double startX=x,startY=y,heading=acrossHeading();
        ElapsedTime timer=new ElapsedTime();
        double maxY=WALL-extent(45)-.60;
        exitClearance=true;
        try{
            while(active()&&timer.seconds()<2.65){
                updatePose();
                if(!active()||!navFits(x,y,h)||side*y<43||
                        Math.abs(wrap(h-heading))>35)return fail("Garden clearance pose outside limits");
                if(Math.abs(y)<=maxY&&Math.abs(x)<=maxY&&
                        returnSweepFits(x,y,h,wrap(heading+180))){
                    robot.stopDrive();
                    if(Math.abs(velocity)<1.5&&Math.abs(omega)<7)return true;
                    sleep(12);continue;
                }
                double left=MAX_EXIT_IN-Math.hypot(x-startX,y-startY);
                if(left<.40||side*x<19)return fail("Garden reverse limit reached");
                double aim=gardenLimitHeading(heading+clip((side*y-55)*8,30),heading);
                double err=wrap(aim-h);
                double p=Math.min(REVERSE_CAP,speedLimit(left-.3,DECEL)/TOP_SPEED);
                if(Math.abs(velocity)>speedLimit(left,DECEL))robot.stopDrive();
                else drive(-p,TURN_COMMAND_SIGN*clip(err*.030,.18));
                state="GARDEN - LIMITED REVERSE";
                report(startX,side*maxY);sleep(12);
            }
            return halt("Garden clearance timed out");
        }finally{exitClearance=false;robot.stopDrive();updatePose();}
    }
    List<ReturnLeg> acquireStageRoute(){
        // A forward line is usually sufficient after the pivot. Only run
        // the more expensive graph search if that line cannot be certified.
        ReturnLeg direct=planLeg(x,y,returnHeading(),stageX,stageY,false,true,stageH,RouteMode.STAGE);
        return direct!=null?Collections.singletonList(direct):planPath(RouteMode.STAGE);
    }
    boolean returnTurnBounded(double target,double tolerance,double deadline){
        ElapsedTime timer=new ElapsedTime();double settled=-1;
        try{
            while(active()&&match.seconds()<deadline&&timer.seconds()<2.2){
                updatePose();double err=wrap(target-returnHeading());
                if(Math.abs(err)<=tolerance){
                    robot.stopDrive();
                    if(Math.abs(omega)<7&&Math.abs(velocity)<1.5){
                        if(settled<0)settled=timer.seconds();
                        if(timer.seconds()-settled>=.075)return true;
                    }else settled=-1;
                }else{
                    settled=-1;
                    if(!returnSweepFits(x,y,returnHeading(),target))return false;
                    double limit=speedLimit(Math.abs(err),TURN_DECEL);
                    if(omega*err>0&&Math.abs(omega)>limit+5)robot.stopDrive();
                    else drive(0,TURN_COMMAND_SIGN*Math.copySign(Math.min(.80,Math.max(.12,limit/TURN_RATE)),err));
                }
                report(secondX,secondY);sleep(12);
            }
        }finally{robot.stopDrive();updatePose();}
        return false;
    }

    // Fresh data only: old frames from before a turn may describe a different
    // direction. Two NEW consecutive observations after settling are needed.
    boolean freshNavFrame(Frame f){
        if(f==null||f.number<=0||f.captured<=0)return false;
        return freshTimes(f.captured,f.updated,System.nanoTime());
    }
    static boolean freshTimes(long captured,long updated,long now){
        return captured>0&&updated>=captured&&now>=updated&&
                (now-captured)*1e-9<=NAV_MAX_AGE_SEC;
    }
    NavScan latestNav(){
        Frame f=vision==null?null:vision.frame;
        return freshNavFrame(f)?f.nav:NavScan.UNKNOWN;
    }
    double scanForwardRoute(ReturnLeg leg){
        if(!visionRoute)return NAV_MAX_LOOK_IN;
        if(leg==null)return 0;
        if((Math.abs(wrap(returnHeading()-leg.heading))>1.5||
                Math.abs(omega)>=7||Math.abs(velocity)>=1.5)&&
            !returnTurnBounded(leg.heading,1.5,driveDeadline()))return 0;
        ElapsedTime timer=new ElapsedTime();
        int last=vision==null?0:vision.frame.number,consecutive=0;
        long settledAt=System.nanoTime();
        double clearance=NAV_MAX_LOOK_IN,need=Math.min(NAV_MIN_LOOK_IN,leg.distance+NAV_STOP_MARGIN);
        while(active()&&timer.seconds()<(parkingNow?PARK_SCAN_WAIT:NAV_SCAN_SEC)&&match.seconds()<driveDeadline()){
            robot.stopDrive();Frame f=vision==null?null:vision.frame;
            if(freshNavFrame(f)&&f.number>last&&f.captured>=settledAt){
                last=f.number;
                if(f.nav.usable&&f.nav.clearTo>=need){
                    consecutive++;clearance=Math.min(clearance,f.nav.clearTo);
                    if(consecutive>=2){visionDecision="VISIBLE PREFIX "+String.format(Locale.US,"%.1f in",clearance);return clearance;}
                }else {consecutive=0;clearance=NAV_MAX_LOOK_IN;visionDecision=f.nav.label();}
            }
            sleep(15);
        }
        visionDecision="SCAN BLOCKED / INSUFFICIENT VIEW";return 0;
    }
    static double pathScore(List<ReturnLeg> legs){
        if(legs==null)return Double.POSITIVE_INFINITY;
        double score=0;for(ReturnLeg l:legs)score+=l.score;return score;
    }
    static final class Candidate{
        final RouteMode mode;final List<ReturnLeg> path;final double clearance;
        Candidate(RouteMode m,List<ReturnLeg> p,double c){mode=m;path=p;clearance=c;}
    }
    Candidate examineCandidate(RouteMode mode,List<ReturnLeg> path){
        if(path==null)return null;
        if(path.isEmpty())return new Candidate(mode,path,NAV_MAX_LOOK_IN);
        state="C6 - SCAN "+mode;
        double clearance=scanForwardRoute(path.get(0));
        telemetry.addData("Candidate "+mode,clearance>0?"OBSERVED PREFIX":"BLOCKED / UNKNOWN");
        telemetry.addData("Visible inches",clearance);telemetry.update();
        return clearance>0?new Candidate(mode,path,clearance):null;
    }
    Candidate examineCandidate(RouteMode mode){return examineCandidate(mode,planPath(mode));}
    Candidate chooseCandidate(){
        // Compare map-legal paths from the same pose, then point the camera
        // at the preferred forward prefix. Scan the alternative if the first
        // is blocked/unknown or if costs are close and time permits.
        // Never claim that one short view certifies the whole route.
        List<ReturnLeg> c=planPath(RouteMode.C_DIRECT),ab=planPath(RouteMode.OUTER_AB);
        double cs=pathScore(c),as=pathScore(ab);
        RouteMode first=cs<=as?RouteMode.C_DIRECT:RouteMode.OUTER_AB;
        RouteMode second=first==RouteMode.C_DIRECT?RouteMode.OUTER_AB:RouteMode.C_DIRECT;
        List<ReturnLeg> fp=first==RouteMode.C_DIRECT?c:ab,sp=first==RouteMode.C_DIRECT?ab:c;
        telemetry.addData("C / A-B estimated route cost","%.1f / %.1f",cs,as);telemetry.update();
        Candidate preferred=examineCandidate(first,fp);
        if(preferred==null)return examineCandidate(second,sp);
        if(sp==null||pathScore(sp)-pathScore(fp)>25||match.seconds()>16.8)return preferred;
        Candidate alternative=examineCandidate(second,sp);
        if(alternative==null)return preferred;
        return pathScore(preferred.path)-.20*preferred.clearance<=
            pathScore(alternative.path)-.20*alternative.clearance?preferred:alternative;
    }
    // Camera view can disappear when the robot turns; do not travel on old
    // evidence. At the end of a short leg require only the remaining travel
    // plus clearance, not an arbitrarily long empty region behind a wall.
    boolean guardedForwardDrive(double p,double steer,double remaining,boolean wallApproach,boolean prefixVerified){
        if(!visionRoute)return drive(p,steer);
        NavScan q=latestNav();
        double braking=Math.max(0,velocity)*(LATENCY+NAV_MAX_AGE_SEC+Math.max(0,velocity)/(2*DECEL));
        // A wall-facing terminal approach naturally loses long-range floor
        // visibility. Only after a complete initial forward scan, creep the
        // final few inches using fresh central floor probes and the full
        // geometric braking check. Never apply this to arbitrary obstacles.
        double angle=Math.abs(wrap(secondH-returnHeading()));
        boolean finalBend=wallApproach&&prefixVerified&&continuousApproach&&remaining<=11&&angle<=20;
        boolean wallCreep=wallApproach&&prefixVerified&&Math.abs(velocity)<8&&q.usable&&
                (finalBend||(remaining<=6&&angle<=8));
        if(wallCreep){
            // Reject a non-floor observation closer than the mapped wall
            // could be, including the near corner of a rotated chassis.
            double rad=Math.toRadians(angle);
            double expected=(WALL+side*y-WIDTH*.5*Math.sin(rad))/Math.cos(rad)-LENGTH*.5;
            if(q.blockedAt<expected-.5){
                visionDecision="UNEXPECTED NEAR OBSTRUCTION";
                robot.stopDrive();visionBlocked=true;return false;
            }
        }
        double usable=q.clearTo;
        if(wallCreep){
            double near=Double.isFinite(q.blockedAt)?Math.min(q.nearCenter,Math.max(0,q.blockedAt-2)):q.nearCenter;
            usable=Math.max(usable,near);
        }
        double margin=wallCreep?2:NAV_STOP_MARGIN;
        double need=Math.max(braking+margin,Math.min(NAV_MIN_LOOK_IN,remaining+margin));
        if(!q.usable||usable<need){
            robot.stopDrive();visionBlocked=true;visionDecision=q.label();
            return false;
        }
        // Slow enough to stop inside the observed prefix. Detection is a
        // floor-occlusion estimate; use conservative speed and reserve margin.
        double loss=DECEL*(LATENCY+NAV_MAX_AGE_SEC);
        double cap=Math.sqrt(loss*loss+2*DECEL*Math.max(0,usable-margin))-loss;
        // Higher ceiling only on a straight, well-aligned C segment.
        // Preserve frame age, braking, stopping margin and footprint checks.
        double ceiling=smoothCommand&&q.clearTo>=36&&
                Math.abs(wrap(returnHeading()-secondH))<1.6&&Math.abs(omega)<10
                ?STRAIGHT_LIMIT:NAV_SLOW_POWER;
        double safePower=Math.min(wallCreep?.18:ceiling,cap/TOP_SPEED);
        if(safePower<.12){robot.stopDrive();visionBlocked=true;return false;}
        return drive(Math.min(p,safePower),steer);
    }
    boolean executeReturnLeg(ReturnLeg leg,boolean terminal,RouteMode mode){
        if(leg==null||!active()||match.seconds()>=driveDeadline())return false;
        updatePose();double gh=mode==RouteMode.PARK?parkHeading:mode==RouteMode.STAGE?stageH:secondH;
        ReturnLeg measured=planLeg(x,y,returnHeading(),leg.tx,leg.ty,leg.reverse,terminal,gh,mode);
        if(measured==null)return Math.hypot(leg.tx-x,leg.ty-y)<=.5;
        leg=measured;double tolerance=mode==RouteMode.STAGE&&terminal?.4:terminal?1.0:.7,maxPower=terminal&&mode!=RouteMode.STAGE?.55:.80;
        state=mode==RouteMode.PARK?"PARK - FORWARD TO "+(selectedPark==null?"C5":selectedPark):
            mode==RouteMode.STAGE?"C6 - REVERSE / ALIGN AT C1-C2 ENTRY":"C6 - CAMERA FORWARD "+mode;
        visionBlocked=false;
        if((Math.abs(wrap(returnHeading()-leg.heading))>1.5||Math.abs(omega)>=7||Math.abs(velocity)>=1.5)
                &&!returnTurnBounded(leg.heading,1.5,driveDeadline()))return false;
        updatePose();
        if(!returnSegmentFits(x,y,leg.tx,leg.ty,leg.heading))return false;
        if(!leg.reverse&&visionRoute){
            if(scanForwardRoute(leg)<=0){visionBlocked=true;return false;}
        }
        double bearing=Math.toRadians(wrap(leg.heading+(leg.reverse?180:0)));
        double ux=Math.cos(bearing),uy=Math.sin(bearing);
        ElapsedTime progress=new ElapsedTime(),obstacleWait=new ElapsedTime();
        boolean waiting=false;
        double bestDistance=Math.hypot(leg.tx-x,leg.ty-y);
        try{
            while(active()&&match.seconds()<driveDeadline()){
                updatePose();double dx=leg.tx-x,dy=leg.ty-y,dist=Math.hypot(dx,dy);
                double remain=dx*ux+dy*uy,cross=dy*ux-dx*uy;
                if(dist<=tolerance){
                    robot.stopDrive();if(Math.abs(velocity)<1.5&&Math.abs(omega)<7)return true;
                }else{
                    if(remain<-.45||Math.abs(cross)>(mode==RouteMode.C_DIRECT?.8:3))return false;
                    if(dist<bestDistance-.10){bestDistance=dist;progress.reset();}
                    double aim=wrap(leg.heading+clip(cross*4,mode==RouteMode.C_DIRECT?3:7));
                    double err=wrap(aim-returnHeading());
                    double limit=speedLimit(Math.max(0,remain),DECEL);
                    double p=Math.max(.13,Math.min(maxPower,limit/TOP_SPEED));
                    if(Math.abs(err)>12)p=Math.min(p,.30);
                    if(Math.abs(velocity)>limit+1&&velocity*(leg.reverse?-1:1)>0)robot.stopDrive();
                    else{
                        double steer=TURN_COMMAND_SIGN*clip(err*.030,mode==RouteMode.C_DIRECT?.10:.20);
                        if(!leg.reverse&&visionRoute){
                            visionBlocked=false;
                            boolean moved=guardedForwardDrive(p,steer,remain,terminal&&mode!=RouteMode.STAGE&&mode!=RouteMode.PARK,true);
                            if(!moved&&visionBlocked){
                                if(!waiting){waiting=true;obstacleWait.reset();}
                                state=parkingNow?"PARK - BLOCKED / WAIT":"C6 - CAMERA STOP / WAIT";
                                if(obstacleWait.seconds()>(parkingNow?.65:.45))return false;
                                report(leg.tx,leg.ty);sleep(15);continue;
                            }
                            if(waiting){waiting=false;progress.reset();}
                        }else drive((leg.reverse?-1:1)*p,steer);
                    }
                }
                if(progress.seconds()>1.0)return false;
                report(leg.tx,leg.ty);sleep(12);
            }
        }finally{robot.stopDrive();updatePose();}
        return false;
    }
    boolean follow(List<ReturnLeg> route,RouteMode mode){
        if(route==null)return false;
        for(int i=0;i<route.size();i++){
            if(!active()||!executeReturnLeg(route.get(i),i==route.size()-1,mode))return false;
        }
        return active();
    }
    // Local coordinates u (outward) and v (toward C6), mirrored for BLUE.
    final class Motion {
        final double u0=side*x,v0=-side*y,lane=cLaneCenter();
        final double length=-side*secondY-v0,entry=-C_BLEND_END-v0,finish=-side*secondY-C_BLEND_END;
        double along(){return -side*y-v0;}
        double lateral(){return side*x;}
        double frac(double n){return Math.max(0,Math.min(1,n));}
        double value(double d){
            double t=frac(1-d/entry),q=frac((d+v0-C_BLEND_END)/finish);
            return lane+(u0-lane)*t*t+(C6_X-lane)*q*q*(3-2*q);
        }
        double slope(double d){
            double t=frac(1-d/entry),q=frac((d+v0-C_BLEND_END)/finish);
            return -2*(u0-lane)*t/entry+(C6_X-lane)*6*q*(1-q)/finish;
        }
        double heading(double d){
            return wrap(secondH+Math.toDegrees(Math.atan(slope(d))));
        }
        boolean fitsProfile(){
            if(!active()||!directCorridor||!navFits(x,y,returnHeading()))return false;
            if(entry<13||finish<13||Math.abs(u0-lane)>4)return false;
            if(!returnSweepFits(x,y,returnHeading(),heading(0)))return false;
            int steps=(int)Math.ceil(length*5);
            double px=x,py=y,ph=heading(0);
            for(int i=1;i<=steps;i++){
                double d=length*i/steps,lat=value(d);
                double tx=side*lat,ty=-side*(v0+d);
                double th=heading(d);
                if(!returnSweepFits(px,py,ph,th)||!returnSegmentFits(px,py,tx,ty,th)||
                        !returnSegmentFits(px,py,tx,ty,ph))return false;
                px=tx;py=ty;ph=th;
            }
            return returnSweepFits(px,py,ph,secondH);
        }
    }

    boolean driveMotion(Motion m){
        double best=-1;
        ElapsedTime stalled=new ElapsedTime(),wait=new ElapsedTime();
        boolean blocked=false;
        try{
            while(active()&&match.seconds()<RETURN_DRIVE_END){
                updatePose();
                if(!active()||!navFits(x,y,returnHeading()))return false;
                double d=m.along(),remaining=m.length-d,err=m.value(d)-m.lateral();
                double v=-side*y;
                boolean straight=Math.abs(v)<C_BLEND_END;
                if(v>=-C_BLEND_END&&entryEnd<0)entryEnd=match.seconds();
                if(v>=C_BLEND_END&&cruiseEnd<0)cruiseEnd=match.seconds();
                if(remaining<-.65||d<-.7||Math.abs(err)>(straight?C_TRACK_IN:1.05))return false;
                if(remaining<=.48){
                    robot.stopDrive();
                    if(Math.abs(velocity)<1.5&&Math.abs(omega)<7)
                        return Math.hypot(x-secondX,y-secondY)
                                <=FINAL_POSITION_TOL;
                    sleep(12);continue;
                }
                if(d>best+.1){best=d;stalled.reset();}
                if(stalled.seconds()>.85)return false;
                // Use measured velocity for curvature feed-forward. Correct
                // heading and lateral displacement continuously with the IMU.
                double tangent=m.heading(d);
                double aim=wrap(tangent+clip(err*(straight?5.5:6.0),straight?3:7));
                double error=wrap(aim-returnHeading());
                if(Math.abs(error)>18)return false;
                double cruise=BEND_LIMIT;
                if(straight){
                    // Ease back to bend speed before the last support.
                    double distToBend=C_BLEND_END-v;
                    double bendV=BEND_LIMIT*TOP_SPEED;
                    double cap=Math.sqrt(bendV*bendV+2*DECEL*Math.max(0,distToBend-4));
                    cruise=Math.min(STRAIGHT_LIMIT,cap/TOP_SPEED);
                    if(Math.abs(err)>.20||Math.abs(error)>2)cruise=BEND_LIMIT;
                }
                double limit=speedLimit(remaining,DECEL);
                double p=Math.max(.12,Math.min(cruise,limit/TOP_SPEED));
                if(Math.abs(error)>6)p=Math.min(p,.38);
                double yawPerIn=wrap(m.heading(Math.min(m.length,d+.5))-tangent)/.5;
                double yawRate=yawPerIn*Math.min(Math.abs(velocity),p*TOP_SPEED);
                double steer=TURN_COMMAND_SIGN*clip(error*.045+yawRate/TURN_RATE,straight?.13:.24);
                p=Math.min(p,1-Math.abs(steer));
                state=straight?"C6 - STRAIGHT":"C6 - CURVED APPROACH";
                if(Math.abs(velocity)>limit+1)robot.stopDrive();
                else{
                    smoothCommand=straight;continuousApproach=!straight&&v>=C_BLEND_END;
                    visionBlocked=false;
                    boolean moved=guardedForwardDrive(p,steer,remaining,true,true);
                    smoothCommand=false;continuousApproach=false;
                    if(!moved&&visionBlocked){
                        if(!blocked){blocked=true;wait.reset();}
                        state="C6 - CAMERA STOP";
                        if(wait.seconds()>.45)return false;
                    }else if(blocked){blocked=false;stalled.reset();}
                }
                telemetry.addData("Phase 3 elapsed","%.2f s",match.seconds()-transitStart);
                telemetry.addData("Track error","%.2f in",err);
                report(secondX,secondY);
                sleep(12);
            }
            return false;
        }finally{smoothCommand=false;continuousApproach=false;robot.stopDrive();updatePose();}
    }

    boolean finishAtSecondShootingPose(){
        robot.setIntake(0);robot.setFeeder(0);robot.stopDrive();updatePose();
        if(!navFits(secondX,secondY,secondH))return fail("C6 target blocked by map or partner");
        state="C6 - PLAN STAGING";
        transitStart=match.seconds();
        stageY=side*56.5;
        exitStyle="limited reverse + camera forward";
        if(!clearGardenForTurn())return false;
        visionBlocked=false;
        boolean arrived=follow(acquireStageRoute(),RouteMode.STAGE);
        // One replan after settling in the open end zone. Never convert
        // an unknown camera view, bad pose or expired timer to permission.
        if(!arrived&&active()&&!visionBlocked&&match.seconds()<RETURN_DRIVE_END-4){
            robot.stopDrive();sleep(90);updatePose();
            if(active()&&navFits(x,y,h)&&side*y>42&&Math.abs(velocity)<1.5&&
                    Math.abs(omega)<7&&(!visionRoute||latestNav().usable)){
                exitStyle="forward replan";
                arrived=follow(acquireStageRoute(),RouteMode.STAGE);
            }
        }
        if(!arrived||Math.hypot(x-stageX,y-stageY)>FINAL_POSITION_TOL)
            return fail("C1/C2 entry turning bay not reached");
        // Point directly along the first legal segment when scanning,
        // avoiding an extra stop at 90 degrees before the C-lane merge.

        exitEnd=match.seconds();
        boolean crossed=false;
        Motion cross=new Motion();
        if(SMOOTH_TRANSIT&&directCorridor&&cross.fitsProfile()){
            // A continuous route is preferred only after the actual
            // stopped pose, turn, all samples and camera prefix pass.
            state="C6 - CHECK CONTINUOUS LANE";
            double entry=cross.heading(0);
            if(!returnTurnBounded(entry,1.35,RETURN_DRIVE_END))
                return fail("C entrance turn blocked");
            ReturnLeg prefix=new ReturnLeg(secondX,secondY,entry,false,cross.length,0);
            if(!visionRoute||scanForwardRoute(prefix)>0){
                selectedRoute="C_DIRECT";crossStyle="continuous forward";
                if(!driveMotion(cross))return fail("C run blocked, stale camera or tracking limit");
                crossed=true;
            }else{
                crossStyle="C view blocked, checking outer";
                Candidate ab=examineCandidate(RouteMode.OUTER_AB);
                if(ab==null)return fail("Neither camera route available");
                selectedRoute="OUTER_AB";
                if(!follow(ab.path,RouteMode.OUTER_AB))
                    return fail("Alternate route blocked");
                crossed=true;
            }
        }
        if(!crossed){
            Candidate chosen=chooseCandidate();
            if(chosen==null)return fail("No map-legal route with usable camera view");
            selectedRoute=chosen.mode.toString();
            // Revalidate each leg from the actual pose after scanning.
            List<ReturnLeg> route=chosen.path; // Each leg is revalidated at execution.
            if(!follow(route,chosen.mode)){
                // Never try a lateral turn/reverse while inside the narrow C
                // corridor. Only switch corridors in the open end staging area.
                if(!active()||Math.abs(y)<SUPPORT_CORNER_Y+SUPPORT_END_EXTRA_Y+extent(45)+C6_HIVE_MARGIN+1||
                        match.seconds()>RETURN_DRIVE_END-1.5)
                    return fail("C6 blocked: stop in place");
                RouteMode other=chosen.mode==RouteMode.C_DIRECT?RouteMode.OUTER_AB:RouteMode.C_DIRECT;
                Candidate fallback=examineCandidate(other);
                if(fallback==null)return fail("C6 alternate blocked or unseen");
                selectedRoute=other+" (REPLAN)";
                if(!follow(fallback.path,other))return fail("C6 alternate not completed");
            }
        }
        updatePose();
        if(!active()||Math.hypot(secondX-x,secondY-y)>FINAL_POSITION_TOL)
            return fail("C6 position not reached");
        state="C6 - FINAL IMU ALIGNMENT";
        if(!returnTurnBounded(secondH,FINAL_HEADING_TOL,RETURN_ALIGN_END))
            return fail("C6 final heading not reached");
        robot.stopDrive();updatePose();
        if(!active()||match.seconds()>RETURN_ALIGN_END||
            Math.hypot(secondX-x,secondY-y)>FINAL_POSITION_TOL||
            Math.abs(wrap(secondH-returnHeading()))>FINAL_HEADING_TOL||
            Math.abs(velocity)>=1.5||Math.abs(omega)>=7||!navFits(x,y,h))
            return fail("C6 shooting pose / settling check failed");
        return true;
    }

    // PHASE 5 - DYNAMIC PARKING AFTER C6
    // All travel legs use the intake-side camera in Y mode. A turns off
    // vision for an isolated map-only test. Neither mode sees behind us.
    // Never reverse to get around a suspected partner. Stay in the alliance
    // half and reject every sweep or line intersecting a partner reservation.
    static final class ParkPath{
        final ParkTile tile;
        final List<ReturnLeg> legs;
        final double score;
        ParkPath(ParkTile t,List<ReturnLeg> path){
            tile=t;legs=path;
            ReturnLeg last=path.get(path.size()-1);
            score=pathScore(path)+3*Math.abs(Math.abs(last.ty)-(t==ParkTile.A5?1.5:.5)*TILE_IN)
                +2*Math.abs(Math.abs(last.tx)-57.45);
        }
    }
    double tileCenterY(ParkTile t){return -side*(t==ParkTile.A5?1.5:.5)*TILE_IN;}
    boolean reserved(ParkTile t){
        return (t==ParkTile.A4&&partnerPlan==PartnerPlan.A4_RESERVED)||
               (t==ParkTile.A5&&partnerPlan==PartnerPlan.A5_RESERVED);
    }
    boolean insideParkTile(ParkTile t,double px,double py,double angle){
        double e=extent(angle);
        return !reserved(t)&&navFits(px,py,angle)&&
            Math.abs(px-side*2.5*TILE_IN)+e<=TILE_IN/2&&
            Math.abs(py-tileCenterY(t))+e<=TILE_IN/2;
    }
    // Check a nominal C5 departure before budgeting. The route and tile
    // are rechecked using the stopped C5 pose and actual travel heading.
    boolean hasParkingExit(){
        double savedHeading=parkHeading;
        try{return !parkingOptions(null,c5X(),c5Y(),acrossHeading()).isEmpty();}
        finally{parkHeading=savedHeading;}
    }
    ParkPath parkVia(ParkTile t,double gx,double gy,double[][] via,
                     double sx,double sy,double sh){
        if(reserved(t)||!insideParkTile(t,gx,gy,parkHeading))return null;
        List<ReturnLeg> legs=new ArrayList<>();
        double px=sx,py=sy,ph=sh;
        for(int i=0;i<=via.length;i++){
            boolean end=i==via.length;
            double tx=end?gx:side*via[i][0],ty=end?gy:-side*via[i][1];
            if(Math.hypot(tx-px,ty-py)<1)return null;
            ReturnLeg l=planLeg(px,py,ph,tx,ty,false,end,parkHeading,RouteMode.PARK);
            if(l==null)return null;
            // A meaningful camera view beyond each stop is important.
            // Avoid noses aimed directly into the wall at a short stop.
            double rad=Math.toRadians(l.heading);
            double ax=tx+(LENGTH/2+NAV_MIN_LOOK_IN+.6)*Math.cos(rad);
            double ay=ty+(LENGTH/2+NAV_MIN_LOOK_IN+.6)*Math.sin(rad);
            if(visionRoute&&(Math.abs(ax)>WALL||Math.abs(ay)>WALL))return null;
            legs.add(l);px=tx;py=ty;ph=l.heading;
        }
        return new ParkPath(t,legs);
    }
    void addParkingOption(List<ParkPath> choices,ParkPath path,Double avoid){
        if(path==null||path.legs.isEmpty())return;
        ReturnLeg lead=path.legs.get(0);
        if(avoid!=null&&Math.abs(wrap(lead.heading-avoid))<24)return;
        choices.add(path);
    }
    List<ParkPath> parkingOptions(Double avoid){
        return parkingOptions(avoid,x,y,returnHeading());
    }
    List<ParkPath> parkingOptions(Double avoid,double sx,double sy,double sh){
        List<ParkPath> choices=new ArrayList<>();
        parkHeading=side*90; // Parallel to the side wall, toward lower RED rows.
        if(partnerPlan==PartnerPlan.UNKNOWN||!navFits(sx,sy,sh))return choices;
        for(ParkTile t:ParkTile.values()){
            if(reserved(t))continue;
            // Offset slightly inward for turn clearance, and away from an
            // adjacent partner reservation. Test several lateral approaches.
            for(double dx:new double[]{57.45,57.1,57.7}){
                for(double dy:new double[]{0,1.55,-1.55}){
                    double gx=side*dx,gy=tileCenterY(t)-side*dy;
                    addParkingOption(choices,parkVia(t,gx,gy,new double[][]{},sx,sy,sh),avoid);
                    // Three segments can approach A5 parallel to a partner
                    // parked below it, leaving the turning sweep outside A4.
                    if(t==ParkTile.A5){
                        for(double ly:new double[]{41.5,43.0,45.0})
                            addParkingOption(choices,parkVia(t,gx,gy,new double[][]{
                                {48,56},{dx,ly}},sx,sy,sh),avoid);
                    }
                    for(double mx:new double[]{45,47,48.5,49.7,52,54}){
                        for(double my:new double[]{39.5,40.5,44,48,52,55,57}){
                            addParkingOption(choices,parkVia(t,gx,gy,new double[][]{{mx,my}},sx,sy,sh),avoid);
                        }
                    }
                }
            }
        }
        choices.sort((a,b)->{
            if(a.tile!=b.tile)return a.tile==preferredPark?-1:1;
            return Double.compare(a.score,b.score);
        });
        return choices;
    }
    boolean settledInTile(ParkTile t){
        return active()&&insideParkTile(t,x,y,returnHeading())&&
            Math.abs(velocity)<1.5&&Math.abs(omega)<7;
    }
    boolean parkedStop(ParkTile t){
        robot.stopDrive();updatePose();
        if(!settledInTile(t))return false;
        parkStatus="Estimated full footprint in "+t;
        parkReached=match.seconds();state="DONE - PARKED "+t;
        return true;
    }
    boolean parkingFailure(String reason){
        robot.stopDrive();parkStatus=reason;state="STOPPED - PARKING INCOMPLETE";
        return fail(reason);
    }
    // Use fresh observations after turning, and wait briefly if the
    // partner is crossing. A non-floor patch is a possible obstruction,
    // including tape or shadows. Its position is only an estimate.
    boolean inspectParkingView(){
        robot.stopDrive();
        long since=System.nanoTime();
        int last=-1,clean=0,blocked=0;
        double nearest=Double.POSITIVE_INFINITY;
        ElapsedTime t=new ElapsedTime();
        while(active()&&match.seconds()<PARK_END&&t.seconds()<PARK_SCAN_WAIT){
            Frame f=vision==null?null:vision.frame;
            if(freshNavFrame(f)&&f.captured>=since&&f.number!=last){
                last=f.number;
                if(!f.nav.usable){clean=blocked=0;nearest=Double.POSITIVE_INFINITY;}
                else if(Double.isFinite(f.nav.blockedAt)&&f.nav.blockedAt<=42){
                    clean=0;blocked++;nearest=Math.min(nearest,f.nav.blockedAt);
                }else{
                    blocked=0;nearest=Double.POSITIVE_INFINITY;
                    if(++clean>=2){visionDecision="Parking view sampled";return true;}
                }
            }
            sleep(12);
        }
        if(!active()||!latestNav().usable||blocked<2||nearest<=NAV_MIN_LOOK_IN)return false;
        // The floor detector has no class ID. Reserve the whole observed
        // strip, with margin, and search again. No slot stays marked free
        // just because the partner was expected to park somewhere else.
        updatePose();
        double rad=Math.toRadians(returnHeading()),ux=Math.cos(rad),uy=Math.sin(rad);
        reserveObstruction(nearest,ux,uy);
        visionDecision="Obstacle reserved at "+Math.round(nearest)+" in";
        return navFits(x,y,returnHeading());
    }
    void reserveObstruction(double nearest,double ux,double uy){
        // First visible surface has unknown lateral position. Cover the
        // observed swath plus a robot extending to either side of it.
        double half=LENGTH/2;
        double ox=x+ux*(nearest+LENGTH/2+half),oy=y+uy*(nearest+LENGTH/2+half);
        double lateral=WIDTH+NAV_HALF_SWATH;
        double ex=half*Math.abs(ux)+lateral*Math.abs(uy);
        double ey=half*Math.abs(uy)+lateral*Math.abs(ux);
        fieldObstacles.add(new FieldBox("POSSIBLE PARTNER",ox-ex,ox+ex,oy-ey,oy+ey,PARTNER_MARGIN));
    }
    boolean parkAfterLaunch(){
        parkingNow=true;robot.stopAll();retractIfPresent();updatePose();
        if(!active()||!navFits(x,y,returnHeading())||
            Math.hypot(x-secondX,y-secondY)>FINAL_POSITION_TOL||
            Math.abs(wrap(returnHeading()-secondH))>FINAL_HEADING_TOL)
            return parkingFailure("Invalid C6 departure pose");
        if(partnerPlan==PartnerPlan.UNKNOWN||partnerPlan==PartnerPlan.C6_RESERVED)
            return parkingFailure("C6 / partner plan conflict");
        if(!hasParkingExit())return parkingFailure("Partner reservation / map blocks both parking paths");
        // PHASE 5A. Turn first so the intake camera can inspect the
        // C6 -> C5 leg. No reverse out of C6 with the camera facing away.
        parkHeading=side*90;
        state="PARK - CHECK C5";parkStatus="C6 to C5";
        ReturnLeg approach=planLeg(x,y,returnHeading(),c5X(),c5Y(),false,true,parkHeading,RouteMode.PARK);
        if(approach==null||!executeReturnLeg(approach,true,RouteMode.PARK)||
                Math.hypot(x-c5X(),y-c5Y())>1.25)
            return parkingFailure("C5 blocked, unseen or not reached");
        // PHASE 5B. Select a mapped route and inspect its actual first
        // heading. The first leg still requires fresh post-turn frames.
        // Never clear a partner reservation just because a scan looks empty.
        Double avoid=null;
        for(int attempt=0;attempt<2&&active()&&match.seconds()<PARK_END;attempt++){
            robot.stopDrive();updatePose();
            List<ParkPath> paths=parkingOptions(avoid);
            if(paths.isEmpty())return parkingFailure("No available A5/A4 path");
            ParkPath path=paths.get(0);selectedPark=path.tile;
            parkStatus=(attempt==0?"Selected ":"Alternate ")+selectedPark;
            if(visionRoute){
                double aim=path.legs.get(0).heading;
                if(!returnTurnBounded(aim,1.5,PARK_END))return parkingFailure("Cannot aim along parking path");
                int boxes=fieldObstacles.size();
                if(!inspectParkingView())return parkingFailure("Parking prefix unseen or blocked nearby");
                if(fieldObstacles.size()>boxes){
                    avoid=aim;continue;
                }
            }
            boolean interrupted=false;
            for(int i=0;i<path.legs.size();i++){
                ReturnLeg leg=path.legs.get(i);
                state="PARK - CHECK "+selectedPark;
                if(!active()||match.seconds()>=PARK_END)return parkingFailure("Parking deadline");
                // executeReturnLeg recomputes geometry from actual pose,
                // checks two fresh post-turn camera frames, and monitors
                // projected braking distance continuously in Y mode.
                if(!executeReturnLeg(leg,i==path.legs.size()-1,RouteMode.PARK)){
                    robot.stopDrive();updatePose();
                    if(parkedStop(selectedPark))return true;
                    if(!active()||!visionRoute||!visionBlocked)
                        return parkingFailure("Parking leg failed or timed out");
                    // Never route around a stale/disconnected camera.
                    if(!latestNav().usable)return parkingFailure("Parking camera unavailable");
                    // A different direction is eligible only at the C5
                    // decision point with a fresh post-stop observation.
                    if(Math.hypot(x-c5X(),y-c5Y())>2.0||i!=0||!inspectParkingView())
                        return parkingFailure("Partner / obstruction during parking");
                    avoid=leg.heading;interrupted=true;break;
                }
            }
            if(interrupted)continue;
            if(parkedStop(selectedPark))return true;
            if(!returnTurnBounded(parkHeading,1.5,PARK_END)||!parkedStop(selectedPark))
                return parkingFailure("Parking footprint or alignment incomplete");
            return true;
        }
        return parkingFailure("Parking route still blocked or out of time");
    }

    private boolean launchPreloads(RevColorSensorV3 sensor,double threshold,boolean positionFirst){
        final int targetCount=positionFirst?FIRST_TARGET_COUNT:targetForPickup();
        final double launchTimeout=positionFirst?TIMEOUT_SEC:SECOND_TIMEOUT_SEC-FINAL_CLEAR_SEC;
        if(targetCount==0){lastLaunchCount=0;robot.stopAll();return false;}
        int passages=0, entries=0;
        double lastPassage=-1;
        lastLaunchCount=0;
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
            boolean spunUp = positionFirst && rpm >= MIN_RPM;
            double readySince=-1;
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
                    : timer.seconds() < launchTimeout)) {

                if(!positionFirst){
                    updatePose();
                    if(!finalClearing&&match.seconds()>=parkFeedCutoff){
                        // Stop loading, then let the flywheel clear any last
                        // pollen while the chassis remains stationary.
                        robot.setFeeder(0);robot.setIntake(0);
                        result="Parking time reserved";
                        ElapsedTime tail=new ElapsedTime();
                        while(active()&&tail.seconds()<FINAL_CLEAR_SEC)sleep(10);
                        break;
                    }
                    if(!active()||!navFits(x,y,h)||Math.hypot(x-secondX,y-secondY)>FINAL_POSITION_TOL||
                        Math.abs(wrap(secondH-returnHeading()))>FINAL_HEADING_TOL){
                        shotPoseLost=true;result="C6 pose drift - launch aborted";break;
                    }
                }
                double cm = sensor.getDistance(DistanceUnit.CM);
                boolean distanceValid = Double.isFinite(cm) && cm > 0;
                samples++;
                if (distanceValid) {
                    minDistance = Math.min(minDistance, cm);
                    maxDistance = Math.max(maxDistance, cm);
                }
                sampleRate = samples / Math.max(0.001, timer.seconds());
                boolean clear = isClear(cm,threshold);
                double now = timer.seconds();
                boolean near = isNear(cm,threshold);
                nearSince = near ? (nearSince < 0 ? now : nearSince) : -1;
                clearSince = clear ? (clearSince < 0 ? now : clearSince) : -1;
                boolean newPassage=false;
                if (!finalClearing && clearSince >= 0 && now - clearSince >= LAUNCH_DEBOUNCE_SEC) {
                    if (armed && present && firstFeedAt >= 0) {
                        if (passages < targetCount) {passages++;newPassage=true;lastPassage=now;}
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
                // Inactivity ends an attempt, never credits a missing passage.
                // Include RPM recovery time after feeding starts.
                if(!positionFirst&&!finalClearing&&firstFeedAt>=0&&
                        now-Math.max(firstFeedAt,lastPassage)>=NO_PASSAGE_SEC){
                    robot.setIntake(0);robot.setFeeder(0);
                    result="No passage for 1.2 seconds";
                    ElapsedTime tail=new ElapsedTime();
                    while(active()&&tail.seconds()<FINAL_CLEAR_SEC)sleep(10);
                    break;
                }
                if (passages >= targetCount && !finalClearing) {
                    robot.setIntake(0);
                    intakeOn = false;
                    robot.setFeeder(0);
                    feeding = false;
                    finalClearing = true;
                    finalSince = now;
                }
                if (finalClearing && now - finalSince >= exitSec) {
                    result = targetCount+" passages detected";
                    break;
                }
                if (firstRpm || rpmTimer.milliseconds() >= 50) {
                    rpm = robot.getLauncherVelocity() * 60.0 / TICKS_PER_REV;
                    rpmTimer.reset();
                    firstRpm = false;
                }
                // Initial spin-up, then allow normal speed dips between shots.
                if(positionFirst){
                    if(rpm>=MIN_RPM)spunUp=true;
                }else{
                    // Require a sustained near-target speed before each
                    // restart; cut both feed mechanisms at the RPM floor.
                    if(rpm<MIN_RPM || !Double.isFinite(rpm)){
                        spunUp=false;readySince=-1;
                    }else if(!spunUp){
                        if(rpm>=SPINUP_RPM){
                            if(readySince<0)readySince=now;
                            if(now-readySince>=SECOND_READY_DWELL_SEC)spunUp=true;
                        }else readySince=-1;
                    }
                }
                // RPM dips are diagnostic only: never double-count sensor passages.
                if (rpm >= MIN_RPM) rpmDipArmed = true;
                if (rpmDipArmed && rpm < 2350 && firstFeedAt >= 0) {
                    rpmDips++; rpmDipArmed = false;
                }
                boolean enable = spunUp && rpm >= MIN_RPM && !finalClearing;
                // Strict sensor-passage target. No credit for an empty sensor.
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
                    nextPulse = Math.max(nextPulse, now +
                        (positionFirst&&newPassage?FIRST_CONFIRMED_REST_SEC:restSec));
                } else if (!intakeOn && canIntake) {
                    robot.setIntake(RobotHardware.INTAKE_POWER);
                    intakeOn = true;
                    pulseSince = now;
                }
                // Limit display updates, not sensor polling.
                if (display.milliseconds() >= 250) {
                    telemetry.addData("Pollen count", "%d / %d", passages, targetCount);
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
                    telemetry.addLine("STOP: end autonomous");
                    telemetry.update();
                    display.reset();
                }
                sleep(10);
            }
            if (finalClearing && timer.seconds() >= finalSince + exitSec
                    && active() && !result.equals("Manual abort")) {
                result = targetCount+" passages detected";
            } else if (!finalClearing && timer.seconds() >= launchTimeout
                    && !result.equals("Manual abort")) {
                result = "Safety timeout";
            }
            boolean success=active() && !result.equals("Manual abort") && finalClearing && timer.seconds()>=finalSince+exitSec && passages>=targetCount;
            lastLaunchReason=result;
            telemetry.addData("Launch result",success?targetCount+" passages; exit clearing completed":result);
            telemetry.addData("Launch passages",passages);
            telemetry.addData("Match seconds remaining", "%.1f", 29-match.seconds());
            telemetry.addData("Transition", success ? "READY FOR TURN" : passages<targetCount ? "COUNT UNVERIFIED" : "BLOCKED: clearing incomplete or match ended");telemetry.update();
            return success;
        } finally {lastLaunchCount=passages;robot.stopAll();retractIfPresent();}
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
        double lastFrameTime=-1;
        String lastEvidence="WAITING FOR PICKUP";
        int total(){return Math.min(GARDEN_TARGET_COUNT,sensorOnly+cameraOnly+fused);}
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
            }else if(total()<GARDEN_TARGET_COUNT){
                if(fromCamera){cameraOnly++;cameraCredits.addLast(now);lastEvidence="CAMERA PICKUP ESTIMATE";}
                else {sensorOnly++;sensorCredits.addLast(now);lastEvidence="SENSOR TRANSITION";}
            }
        }
        void update(double cm,double threshold,double now,boolean yellow,Frame frame,
                    boolean fresh,boolean forward,double x,double y,double h){
            if(passage.update(cm,threshold,now,yellow) && forward)record(false,now);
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
                boolean corridor=Math.abs(ball.x-axisX(ball.y))<=150 && bottom>=300 && ball.area>=260;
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
                    countedCameraIds.add(t.id);
                    record(true,now);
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
    // PHASE 3 VISION: conservative floor-occlusion observations.
    // A missing/changed floor patch is POTENTIAL blockage (including tape,
    // shadows and pollen), not semantic robot recognition. A gray robot can
    // resemble the floor. Camera has a near-field and side blind region.
    // Test with a stationary partner mock-up at several measured distances.
    static final class NavScan{
        static final NavScan UNKNOWN=new NavScan(false,0,0,Double.POSITIVE_INFINITY);
        final boolean usable;final double clearTo,firstVisible,blockedAt,nearCenter;
        NavScan(boolean u,double c,double f,double b){this(u,c,f,b,0);}
        NavScan(boolean u,double c,double f,double b,double near){usable=u;clearTo=c;firstVisible=f;blockedAt=b;nearCenter=near;}
        String label(){
            return !usable?"UNKNOWN VIEW":Double.isFinite(blockedAt)?
                String.format(Locale.US,"POTENTIAL BLOCK %.0f in / clear %.0f",blockedAt,clearTo):
                String.format(Locale.US,"VISIBLE PREFIX %.0f in",clearTo);
        }
    }
    static double[] floorPixel(int w,int h,double ahead,double lateral){
        // Distance is measured from the physical leading edge, not lens.
        Mount m=mount;
        double dx=ahead+LENGTH/2-NAV_CAMERA_FORWARD_IN,dy=-lateral-m.left;
        double fwd=dx*Math.cos(m.yaw)+dy*Math.sin(m.yaw);
        lateral=dx*Math.sin(m.yaw)-dy*Math.cos(m.yaw);
        double pitch=m.pitch;
        double z=fwd*Math.cos(pitch)+NAV_CAMERA_HEIGHT_IN*Math.sin(pitch);
        if(z<=0)return null;
        double down=NAV_CAMERA_HEIGHT_IN*Math.cos(pitch)-fwd*Math.sin(pitch);
        double f=w/(2*Math.tan(Math.toRadians(NAV_CAMERA_HFOV/2)));
        return new double[]{w/2.0+f*lateral/z,h/2.0+f*down/z};
    }
    static int classifyFloorPatch(byte[] hsv,int w,int h,double ahead,double lateral){
        double[] p=floorPixel(w,h,ahead,lateral);
        if(p==null)return -1;
        int u=(int)Math.round(p[0]),v=(int)Math.round(p[1]),radius=3;
        if(u<radius||v<radius||u>=w-radius||v>=h-radius)return -1;
        int floor=0,total=0;
        for(int j=-radius;j<=radius;j+=2)for(int i=-radius;i<=radius;i+=2){
            int idx=((v+j)*w+u+i)*3;
            if(idx<0||idx+2>=hsv.length)return -1;
            int sat=hsv[idx+1]&255,val=hsv[idx+2]&255;
            if(sat<=NAV_FLOOR_MAX_SAT&&val>=NAV_FLOOR_MIN_VAL&&val<=NAV_FLOOR_MAX_VAL)floor++;
            total++;
        }
        return floor>=.80*total?1:0;
    }
    static NavScan observeFloor(byte[] hsv,int w,int h){
        if(hsv==null||hsv.length<w*h*3||w<32||h<32)return NavScan.UNKNOWN;
        double first=Double.POSITIVE_INFINITY,clear=0,blocked=Double.POSITIVE_INFINITY,nearClear=0;
        // Probe every inch of projected floor. Test every visible patch
        // even if the full footprint is not yet in frame. A partial row
        // can veto travel, but never certifies full-width clearance.
        for(int d=4;d<=NAV_MAX_LOOK_IN;d++){
            int visible=0;
            boolean bad=false,center=false;
            for(int lat=-(int)NAV_HALF_SWATH;lat<=(int)NAV_HALF_SWATH;lat++){
                int q=classifyFloorPatch(hsv,w,h,d,lat);
                if(q<0)continue;
                visible++;
                if(q==0)bad=true;
                if(lat==0&&q==1)center=true;
            }
            boolean complete=visible==2*(int)NAV_HALF_SWATH+1;
            if(complete&&!Double.isFinite(first))first=d;
            if(bad){blocked=Math.min(blocked,d);continue;}
            if(Double.isFinite(blocked))continue;
            if(center&&d<=12)nearClear=d;
            if(complete)clear=d;
            else if(Double.isFinite(first))break;
        }
        // Camera cannot certify an unseen near zone. Allow a conservative
        // scan only when the first complete cross-section is close enough.
        boolean usable=Double.isFinite(first)&&first<=NAV_MAX_BLIND_IN;
        if(Double.isFinite(blocked))clear=Math.min(clear,Math.max(0,blocked-2));
        if(!usable)return new NavScan(false,0,Double.isFinite(first)?first:0,blocked);
        return new NavScan(true,Math.max(0,clear),first,blocked,nearClear);
    }

    // A1 only. Per-frame 4 px samples preserve the foreground even when
    // the bright wall fills the top of the approach window.
    static final int FLOOR=0, POLLEN=1, WHITE=2, OTHER=3;
    static byte[] gardenSamples(byte[] hsv,int w,int height,List<Ball> balls){
        if(w!=640||height!=480||hsv==null||hsv.length<w*height*3)return null;
        byte[] grid=new byte[160*120];
        for(int v=240;v<480;v+=4)for(int u=0;u<640;u+=4){
            int k=(v*w+u)*3,hue=hsv[k]&255,sat=hsv[k+1]&255,val=hsv[k+2]&255;
            int type=OTHER;
            if(sat<=NAV_FLOOR_MAX_SAT&&val>=NAV_FLOOR_MIN_VAL&&val<=NAV_FLOOR_MAX_VAL)type=FLOOR;
            else if(sat<=40&&val>NAV_FLOOR_MAX_VAL)type=WHITE;
            else if(hue>=18&&hue<=55&&sat>=65&&val>=75)
                for(Ball ball:balls)if(u>=ball.r.x&&u<ball.r.x+ball.r.width&&
                        v>=ball.r.y&&v<ball.r.y+ball.r.height){type=POLLEN;break;}
            grid[(v/4)*160+u/4]=(byte)type;
        }
        return grid;
    }
    // Intersect camera rays with the floor. Only samples beyond a mapped
    // perimeter by at least one inch are eligible as wall background.
    static boolean beyondGardenWall(int u,int v,double x,double y,double h){
        double f=320/Math.tan(Math.toRadians(NAV_CAMERA_HFOV/2));
        Mount m=mount;double pitch=m.pitch,a=Math.toRadians(h)+m.yaw;
        double q=(v-240)/f,down=Math.sin(pitch)+q*Math.cos(pitch);
        if(down<=0)return false;
        double scale=NAV_CAMERA_HEIGHT_IN/down;
        double forward=scale*(Math.cos(pitch)-q*Math.sin(pitch));
        double right=scale*(u-320)/f;
        double wx=x+NAV_CAMERA_FORWARD_IN*Math.cos(Math.toRadians(h))-m.left*Math.sin(Math.toRadians(h))+forward*Math.cos(a)+right*Math.sin(a);
        double wy=y+NAV_CAMERA_FORWARD_IN*Math.sin(Math.toRadians(h))+m.left*Math.cos(Math.toRadians(h))+forward*Math.sin(a)-right*Math.cos(a);
        return Math.max(Math.abs(wx),Math.abs(wy))>=WALL+1;
    }
    // A side wall may enter from the left without touching the top.
    // Accept only edge-connected white to the left of the target, outside
    // the center strip, whose floor ray crosses the mapped Y wall.
    static int sideWallEnd(byte[] grid,Ball ball,int v,double x,double y,double h){
        if(ball==null||ball.area<350||ball.r.y+ball.r.height<308||
            Math.abs(x)<24||Math.abs(y)<47||x*y<=0||Math.abs(ball.x-CENTER)>200)return 0;
        Mount m=mount;double a=Math.toRadians(h)+m.yaw,pitch=m.pitch;
        double f=320/Math.tan(Math.toRadians(NAV_CAMERA_HFOV/2));
        double q=(v-240)/f,down=Math.sin(pitch)+q*Math.cos(pitch);
        if(down<=0||Math.signum(y)*Math.cos(a)<.70)return 0;
        double scale=NAV_CAMERA_HEIGHT_IN/down;
        double forward=scale*(Math.cos(pitch)-q*Math.sin(pitch));
        int u=0;
        while(u<Math.min(224,ball.r.x-8)&&grid[v/4*160+u/4]==WHITE){
            double wy=y+NAV_CAMERA_FORWARD_IN*Math.sin(Math.toRadians(h))+m.left*Math.cos(Math.toRadians(h))+forward*Math.sin(a)-scale*(u-320)/f*Math.cos(a);
            if(Math.signum(y)*wy<WALL+1)break;
            u+=4;
        }
        return u>=72?u:0;
    }
    static class Patch {
        int left,top,score,white,other,hits;
        boolean central,near;
        void observe(int u,int v,int pct,double axis){
            if(pct<GARDEN_BLOCK_PERCENT)return;
            hits++;
            // Include any patch intersecting the corrected intake path.
            central|=!Double.isFinite(axis)||Math.abs(u+16-axis)<=116||Math.abs(u+16-320)<=96;
            near|=v+32>=400;
        }
        String reason(){
            if(central)return "CENTER";
            if(near)return "NEAR";
            if(score>=80)return "DENSE";
            if(hits>=3)return "WIDE";
            return "EDGE";
        }
        String label(){return reason()+" "+left+","+top+" "+score+"% patches "+hits;}
    }
    static int gardenScore(byte[] grid,Ball target,double x,double y,double h){
        return gardenScore(grid,target,x,y,h,null);
    }
    static int gardenScore(byte[] grid,Ball target,double x,double y,double h,Patch patch){
        if(grid==null)return -1;
        int worst=0;
        int[] wallEnd=new int[160],sideEnd=new int[120];
        if(target!=null)for(int v=288;v<=428;v+=4)
            sideEnd[v/4]=sideWallEnd(grid,target,v,x,y,h);
        if(target!=null&&target.area>=350&&target.r.y+target.r.height>=308&&
                Math.abs(target.x-CENTER)<=200&&Math.abs(x)>=24&&Math.abs(y)>=47){
            int stop=Math.min(432,target.r.y+target.r.height-20);
            // A white region must extend up out of the ROI, be at least
            // 72 px wide, and stay behind the detected pollen contact row.
            for(int col=20;col<140;col++){
                int v=240;
                while(v<stop&&grid[v/4*160+col]==WHITE)v+=4;
                if(v>288)wallEnd[col]=v;
            }
            for(int row=288;row<stop;row+=4){
                int run=0;
                for(int col=20;col<=140;col++){
                    if(wallEnd[col]>row){run++;continue;}
                    if(run>0&&run<18)for(int j=col-run;j<col;j++)wallEnd[j]=row;
                    run=0;
                }
            }
            for(int col=20;col<140;col++){
                int v=288;
                while(v<wallEnd[col]&&beyondGardenWall(col*4,v,x,y,h))v+=4;
                wallEnd[col]=v;
            }
        }
        for(int top=288;top<=400;top+=16){
            int span=144+(top-288)/2;double axis=axisX(top+16);
            for(int left=320-span;left<=320+span-32;left+=16){
                int bad=0,white=0;
                for(int v=top;v<top+32;v+=4)for(int u=left;u<left+32;u+=4){
                    int type=grid[v/4*160+u/4];
                    if(type==OTHER)bad++;else if(type==WHITE&&v>=wallEnd[u/4]&&u>=sideEnd[v/4]){bad++;white++;}
                }
                if(patch!=null)patch.observe(left,top,bad*100/64,axis);
                if(bad*100/64>worst){
                    worst=bad*100/64;
                    if(patch!=null){patch.left=left;patch.top=top;patch.score=worst;patch.white=white;patch.other=bad-white;}
                }
            }
        }
        return worst;
    }
    private static class Frame {
        final List<Ball> balls;final long updated,captured;final int number;final boolean entryYellow;
        final NavScan nav;
        byte[] gardenGrid;
        final Patch rawPatch=new Patch();int gardenBlock=-1; // assigned before volatile publication
        Frame(List<Ball> b,long u,long capture,int n,boolean yellow,NavScan scan){
            entryYellow=yellow;balls=Collections.unmodifiableList(b);updated=u;captured=capture;number=n;nav=scan;
        }
    }
    private static class Vision implements VisionProcessor {
        volatile Patch block;volatile String overlay="";
        volatile Frame frame=new Frame(Collections.emptyList(),0,0,0,false,NavScan.UNKNOWN);
        private byte[] navPixels;
        private final Mat hsv=new Mat(),mask=new Mat(),hierarchy=new Mat();

        private final List<Track> tracks=new ArrayList<>();
        private int seq,nextId=1;
        @Override public void init(int w,int h,CameraCalibration c){}
        @Override public synchronized Object processFrame(Mat input,long captureTimeNanos) {
            Imgproc.cvtColor(input,hsv,Imgproc.COLOR_RGB2HSV);
            int w=hsv.cols(),h=hsv.rows(),n=w*h*3;
            if(navPixels==null||navPixels.length!=n)navPixels=new byte[n];
            NavScan nav=NavScan.UNKNOWN;
            boolean gotPixels=hsv.get(0,0,navPixels)==n;
            if(gotPixels)nav=observeFloor(navPixels,w,h);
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
            Frame f=new Frame(visible,System.nanoTime(),captureTimeNanos,++seq,entryYellow,nav);
            if(gotPixels){
                f.gardenGrid=gardenSamples(navPixels,w,h,visible);
                f.gardenBlock=gardenScore(f.gardenGrid,null,0,0,0,f.rawPatch);
            }
            frame=f;return f;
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
                p.setStyle(Paint.Style.FILL);p.setTextSize(16*scale);Aim t=ballAim(b);canvas.drawText("ID "+b.id+(t==null?" partial":String.format(Locale.US," %.1f in lens",t.range)),b.r.x*scale,Math.max(14*density,b.r.y*scale),p);p.setStyle(Paint.Style.STROKE);
            }
            p.setColor(Color.GREEN);p.setStyle(Paint.Style.FILL);p.setTextSize(14*density);
            canvas.drawText(f.nav.label(),8*density,18*density,p);
            Patch blocked=block;
            if(blocked!=null){
                p.setStyle(Paint.Style.STROKE);p.setColor(0xffff8000);p.setStrokeWidth(4*scale);
                canvas.drawRect(blocked.left*scale,blocked.top*scale,(blocked.left+32)*scale,(blocked.top+32)*scale,p);
                p.setStyle(Paint.Style.FILL);
            }
            String note=overlay;
            if(!note.isEmpty()){
                p.setColor(0xDC000000);canvas.drawRect(0,30*scale,w,118*scale,p);
                p.setColor(Color.WHITE);float line=54*scale;
                for(String label:note.split("\n")){
                    p.setTextSize(19*scale);
                    float width=p.measureText(label);
                    if(width>w-16*scale&&width>0)p.setTextSize(19*scale*(w-16*scale)/width);
                    canvas.drawText(label,8*scale,line,p);line+=27*scale;
                }
            }
            p.setColor(Color.GREEN);p.setStyle(Paint.Style.STROKE);
            for(double d:new double[]{12,18,24,30,36,42,48})
                for(double lateral:new double[]{-9,0,9}){
                    double[] g=floorPixel(640,480,d,lateral);
                    if(g==null||g[0]<3||g[0]>637||g[1]<3||g[1]>477)continue;
                    float u=(float)(g[0]*scale),v=(float)(g[1]*scale);
                    canvas.drawRect(u-2*density,v-2*density,u+2*density,v+2*density,p);
                }
            p.setColor(Color.RED);p.setStyle(Paint.Style.STROKE);for(int v=(int)ENTRY_Y;v<480;v+=5){
                float mid=(float)axisX(v);
                canvas.drawLine(mid*scale,v*scale,(float)axisX(v+5)*scale,(v+5)*scale,p);
            }
        }
        synchronized void release(){hsv.release();mask.release();hierarchy.release();}
    }
}
