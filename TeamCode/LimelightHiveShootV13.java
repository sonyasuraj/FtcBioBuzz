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
import java.util.ArrayList;
import java.util.PriorityQueue;

/**
 * Combined RED / BLUE HIVE aiming and three-preload autonomous.
 * Requires the existing RobotHardware class, Limelight AprilTag pipeline 0,
 * and exactly three physically preloaded pollen. Start with the intake toward
 * the selected perimeter wall and the rear launcher toward your alliance HIVE.
 * Choose the alliance AND starting wall directly in the Driver Station
 * Autonomous menu before INIT; no gamepad input is used at any time.
 * Before INIT, physically place Wall-E upright. This OpMode never commands
 * its servo. Shared RobotHardware.init() must also leave Wall-E untouched.
 * Leave the next six inches and turning space clear.
 * Back away from the wall, stop, aim, then launch all three.
 * V13: two audience-wall and two scoring-wall Autonomous entries in one file.
 * V13: retain V12 retreat/aim and 2500 RPM target; tolerate the observed
 * recovery RPM jitter; bounded timed volley if the passage sensor is stuck.
 * Correct the near-centerline roundoff in the open wall-side corridor.
 * Requires the V13 RobotHardware.java with a no-pusher init overload.
 * After the volley, plan the shortest mapped path to the alliance loading zone.
 * Starting wall is fixed by the selected Autonomous entry.
 * Start square to that wall with robot center 12.67 inches from centerline.
 * Coordinate parking assumes the mapped field, clear lane and no wheel slip.
 * No garden collection; no active servo control.
 */
public final class LimelightHiveShootV13 {
    private LimelightHiveShootV13() {}

    // Explicitly register distinct alliance/start-wall classes as AUTONOMOUS entries.
    // No annotation on the nested classes: avoid duplicate registration.
    @OpModeRegistrar
    public static void registerHiveAutos(OpModeManager manager) {
        manager.register(new OpModeMeta.Builder()
                .setName("Limelight RED Hive Shoot V13 - Audience")
                .setGroup("BIOBUZZ")
                .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                .build(), LimelightRedHiveShootV13.class);
        manager.register(new OpModeMeta.Builder()
                .setName("Limelight BLUE Hive Shoot V13 - Audience")
                .setGroup("BIOBUZZ")
                .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                .build(), LimelightBlueHiveShootV13.class);
        manager.register(new OpModeMeta.Builder()
                .setName("Limelight RED Hive Shoot V13 - Scoring")
                .setGroup("BIOBUZZ")
                .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                .build(), LimelightRedScoringHiveShootV13.class);
        manager.register(new OpModeMeta.Builder()
                .setName("Limelight BLUE Hive Shoot V13 - Scoring")
                .setGroup("BIOBUZZ")
                .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                .build(), LimelightBlueScoringHiveShootV13.class);
    }

    // Both sides of the selected alliance; never combine opposite-alliance tags.
    private enum Alliance {
        RED(30, 34), BLUE(38, 42);
        final int[] groups;
        Alliance(int first, int second) { groups = new int[]{first, second}; }
        String range() { return groups[0] + "-" + (groups[1]+3); }
    }

    public static final class LimelightRedHiveShootV13 extends HiveShootBase {
        public LimelightRedHiveShootV13() { super(Alliance.RED, -1); }
    }

    public static final class LimelightBlueHiveShootV13 extends HiveShootBase {
        public LimelightBlueHiveShootV13() { super(Alliance.BLUE, -1); }
    }

    public static final class LimelightRedScoringHiveShootV13 extends HiveShootBase {
        public LimelightRedScoringHiveShootV13() { super(Alliance.RED, 1); }
    }

    public static final class LimelightBlueScoringHiveShootV13 extends HiveShootBase {
        public LimelightBlueScoringHiveShootV13() { super(Alliance.BLUE, 1); }
    }

    // Shared implementation, not registered as a menu entry itself.
    public static abstract class HiveShootBase extends LinearOpMode {

        private final RobotHardware robot = new RobotHardware();
        private Limelight3A limelight;
        private RevColorSensorV3 sensor;

        private static final int PIPELINE = 0;
        private final Alliance alliance; // Fixed by the selected Autonomous class.

        private HiveShootBase(Alliance alliance, int startWall) {
            this.alliance = alliance;
            this.startWall = startWall;
        }
        private static final double[] TAG_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

        // Same mounting constants and turn sign as the earlier LL autonomous.
        private static final double CAMERA_HEIGHT_IN = 9.5;
        private static final double TAG_HEIGHT_IN = 50.0;
        private static final double PITCH_UP_DEG = 31.0;
        private static final double AIM_OFFSET_DEG = 0.0;
        private static final double AIM_TOL_DEG = 1.5;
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
        private static final double MAX_FRAME_AGE_MS = 225.0;
        private static final double MAX_NEW_FRAME_GAP_SEC = 0.25;
        private static final double LOCK_SEC = 0.20;
        private static final int LOCK_FRAMES = 3;

        // Trial trim: 50 RPM lower than working V2 for the six-inch closer shot.
        // Retain the working 2500 RPM launch setting; no controller trim.
        private static final double DEFAULT_RPM = 2500.0;
        private static final double TICKS_PER_REV = 28.0;
        private static final double RPM_LOW_TOL = 100.0, RPM_HIGH_TOL = 50.0;
        private static final double RECOVERY_RPM_HIGH_TOL = 85.0;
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
        // A stuck/missing passage sensor cannot confirm three shots. Allow a
        // bounded attempt at feeding three physical preloads, then park.
        private static final double UNCONFIRMED_VOLLEY_SEC = 10.0;
        private static final double SENSOR_STUCK_SEC = 2.0;
        private static final double SENSOR_STUCK_SPAN_CM = 0.04;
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
        private final double targetRpm = DEFAULT_RPM;
        private String visibleIds = "NONE", detectionStatus = "WAITING";
        private String finalStatus = "STOPPED";
        private int passageCount = 0;
        private String pollenSensorStatus = "NOT CHECKED";
        private boolean timedVolley = false;
        private double retreatInches = 0.0;
        private String retreatStatus = "NOT STARTED";

        // Coordinate frame and provisional field geometry from AutoWCV52.
        // Field center = (0,0), +Y = scoring wall, +X = blue half.
        // Heading is intake direction, CCW from +X; positive steer reduces yaw.
        private static final double FIELD_WALL = 70.67, ROBOT_HALF = 9.0;
        private static final double START_ABS_X = 12.67;
        private static final double PARK_ABS_X = 57.10, PARK_ABS_Y = 35.06;
        private static final double HIVE_HALF_X = 32.5;
        private static final double HIVE_HALF_Y = 2*FIELD_WALL/6 + 1.5;
        private static final double HIVE_MARGIN = 1.0, WALL_MARGIN = 0.60;
        private static final double CENTER_SLACK = 0.15;
        // The observed X=12.57 is 0.008 in short of the V12 full-square
        // turn-fit threshold. Permit 0.60 in of estimated corner overlap
        // ONLY in the open end corridor, not near the central hive.
        private static final double END_CORRIDOR_CENTER_SLACK = 0.60;
        private static final double END_CORRIDOR_Y =
                HIVE_HALF_Y+HIVE_MARGIN+ROBOT_HALF*Math.sqrt(2)+1.0;
        private static final double PARK_DRIVE_MAX = 0.65, PARK_DRIVE_MIN = 0.25;
        private static final double PARK_TURN_MAX = 0.40, PARK_TURN_MIN = 0.25;
        private static final double PARK_WAYPOINT_TOL = 1.15, PARK_GOAL_TOL = 1.55;
        private static final double PARK_EST_SPEED = 21.0, PARK_EST_TURN = 100.0;
        private final int startWall; // -1 audience, +1 scoring; fixed by OpMode class.
        private boolean poseValid;
        private int poseLeft, poseRight;
        private double poseYaw, poseX, poseY, poseH, poseScale;
        private double shootDeadline = MAX_RUN_SEC;
        private String parkingStatus = "NOT STARTED";
        private String parkDetail = "No parking command yet", poseFault = "NONE";
        private double parkStartedAt = -1, parkEndedAt = -1;
        private double parkTurnPower, parkDrivePower;
        private int parkLegs;
        private double plannedParkInches = Double.NaN;

        private int side() { return alliance == Alliance.RED ? -1 : 1; }
        private double parkX() { return side()*PARK_ABS_X; }
        private double parkY() { return -side()*PARK_ABS_Y; }

        private void initializePose() {
            poseValid = false;
            poseScale = RobotHardware.TICKS_PER_INCH*RobotHardware.DRIVE_CALIBRATION;
            poseYaw = robot.getHeading();
            poseLeft = robot.getLeftTicks();
            poseRight = robot.getRightTicks();
            poseX = side()*START_ABS_X;
            poseY = startWall*(FIELD_WALL-ROBOT_HALF);
            poseH = startWall*90.0;
            poseValid = Double.isFinite(poseYaw) && Double.isFinite(poseScale) && poseScale > 0;
            if (!poseValid) { parkingStatus = "INVALID POSE SENSORS"; poseFault = "Initial yaw or encoder scale invalid"; }
        }

        // Integrate signed wheel displacement using the IMU midpoint heading.
        // Same encoder and yaw sign conventions as AutoWCV52.
        private boolean samplePose() {
            if (!poseValid) return false;
            double yaw = robot.getHeading();
            int l = robot.getLeftTicks(), r = robot.getRightTicks();
            if (!Double.isFinite(yaw)) { poseFault = "IMU returned non-finite yaw"; poseValid = false; return false; }
            double dh = wrap(yaw-poseYaw);
            double d = ((double)l-poseLeft+(double)r-poseRight)/(2*poseScale);
            // Reject gross encoder jumps/reset or IMU discontinuities.
            if (!Double.isFinite(d) || Math.abs(d)>8 || Math.abs(dh)>80) {
                poseFault = String.format(java.util.Locale.US,"Odometry jump: %.2f in, %.1f deg",d,dh);
                poseValid = false; return false;
            }
            double mid = Math.toRadians(poseH+dh/2);
            poseX += d*Math.cos(mid);
            poseY += d*Math.sin(mid);
            poseH = wrap(poseH+dh);
            poseLeft=l; poseRight=r; poseYaw=yaw;
            return true;
        }

        private static double extent(double heading) {
            double a=Math.toRadians(heading);
            return ROBOT_HALF*(Math.abs(Math.cos(a))+Math.abs(Math.sin(a)));
        }

        private boolean parkFits(double x,double y,double e) {
            double u=side()*x;
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(e)
                    && u >= e-(Math.abs(y)>=END_CORRIDOR_Y?END_CORRIDOR_CENTER_SLACK:CENTER_SLACK)
                    && u+e <= FIELD_WALL-WALL_MARGIN
                    && Math.abs(y)+e <= FIELD_WALL-WALL_MARGIN
                    && (u > HIVE_HALF_X+HIVE_MARGIN+e || Math.abs(y)>HIVE_HALF_Y+HIVE_MARGIN+e);
        }

        // Maximum axis-aligned extent of the 18x18 chassis during the shortest turn.
        private boolean turnFits(double x,double y,double from,double to) {
            double a=wrap(to-from), max=Math.max(extent(from),extent(to));
            double lo=Math.min(from,from+a), hi=Math.max(from,from+a);
            if (Math.ceil((lo-45)/90) <= Math.floor((hi-45)/90)) max=ROBOT_HALF*Math.sqrt(2);
            return parkFits(x,y,max);
        }

        private static final class Point {
            final double x,y;
            Point(double x,double y){this.x=x;this.y=y;}
        }
        private static double distance(Point a,Point b){return Math.hypot(b.x-a.x,b.y-a.y);}
        private static double bearing(Point a,Point b){return Math.toDegrees(Math.atan2(b.y-a.y,b.x-a.x));}

        // Exact segment/expanded rectangle intersection (slab test).
        private boolean lineFits(Point a,Point b,double heading) {
            double e=extent(heading);
            if (!parkFits(a.x,a.y,e)||!parkFits(b.x,b.y,e)) return false;
            double dy=b.y-a.y;
            if(Math.abs(dy)>1e-9) for(double edge:new double[]{-END_CORRIDOR_Y,END_CORRIDOR_Y}){
                double t=(edge-a.y)/dy;
                if(t>0&&t<1&&side()*(a.x+(b.x-a.x)*t)<e-CENTER_SLACK) return false;
            }
            double[] p={side()*a.x,a.y};
            double[] d={side()*(b.x-a.x),b.y-a.y};
            double[] lo={-100,-HIVE_HALF_Y-HIVE_MARGIN-e};
            double[] hi={HIVE_HALF_X+HIVE_MARGIN+e,HIVE_HALF_Y+HIVE_MARGIN+e};
            double enter=0, exit=1;
            for(int i=0;i<2;i++){
                if(Math.abs(d[i])<1e-9){
                    if(p[i]<lo[i]||p[i]>hi[i]) return true;
                } else {
                    double t1=(lo[i]-p[i])/d[i],t2=(hi[i]-p[i])/d[i];
                    enter=Math.max(enter,Math.min(t1,t2));exit=Math.min(exit,Math.max(t1,t2));
                    if(enter>exit) return true;
                }
            }
            return false;
        }

        private static final class Route {
            final List<Point> waypoints;
            final double inches, seconds;
            Route(List<Point> waypoints,double inches,double seconds){
                this.waypoints=waypoints;this.inches=inches;this.seconds=seconds;
            }
        }
        private static final class SearchState {
            final int prev,node;
            final double distance,turns;
            final int legs;
            final SearchState parent;
            SearchState(int prev,int node,double distance,double turns,int legs,SearchState parent){
                this.prev=prev;this.node=node;this.distance=distance;this.turns=turns;
                this.legs=legs;this.parent=parent;
            }
            double cost(){return distance+(turns/360.0+legs)*0.001;}
        }

        // Visibility graph: direct line if clear; otherwise choose the shortest
        // collision-checked polyline through open outer-corridor waypoints.
        // Heading is part of each search state so every turn sweep is checked.
        private Route shortestRoute(double x,double y,double heading) {
            if(!parkFits(x,y,extent(heading))) return null;
            Point start=new Point(x,y), goal=new Point(parkX(),parkY());
            if(distance(start,goal)<=PARK_GOAL_TOL)
                return new Route(new ArrayList<Point>(),0,0);
            List<Point> pts=new ArrayList<>();
            pts.add(start);pts.add(goal);
            for(double u:new double[]{47.5,52,57.1})
                for(double v:new double[]{-55,-40.5,40.5,55})
                    pts.add(new Point(side()*u,v));
            // Initial small outward legs let the wall-start robot gain turn
            // clearance without taking an unnecessary detour.
            for(double u:new double[]{15.5,18,23.5})
                for(double sign:new double[]{-1,1})
                    pts.add(new Point(side()*u,y+sign*6.0));
            int n=pts.size();
            double[][] best=new double[n+1][n];
            for(double[] row:best)Arrays.fill(row,Double.POSITIVE_INFINITY);
            PriorityQueue<SearchState> q=new PriorityQueue<>(
                    (a,b)->Double.compare(a.cost(),b.cost()));
            SearchState initial=new SearchState(-1,0,0,0,0,null);
            best[0][0]=0;q.add(initial);
            while(!q.isEmpty()){
                SearchState s=q.poll();
                if(s.cost()>best[s.prev+1][s.node]+1e-8)continue;
                if(s.node==1){
                    List<Point> path=new ArrayList<>();
                    for(SearchState k=s;k.parent!=null;k=k.parent)path.add(0,pts.get(k.node));
                    return new Route(path,s.distance,s.distance/PARK_EST_SPEED+s.turns/PARK_EST_TURN
                            +s.legs*0.85+1.0);
                }
                Point from=pts.get(s.node);
                double h=s.prev<0?heading:bearing(pts.get(s.prev),from);
                for(int j=1;j<n;j++){
                    if(j==s.node||j==s.prev)continue;
                    Point to=pts.get(j);double dist=distance(from,to);
                    if(dist<1.0)continue;
                    double next=bearing(from,to);
                    if(!turnFits(from.x,from.y,h,next)||!lineFits(from,to,next))continue;
                    SearchState k=new SearchState(s.node,j,s.distance+dist,
                            s.turns+Math.abs(wrap(next-h)),s.legs+1,s);
                    if(k.cost()+1e-8<best[s.node+1][j]){
                        best[s.node+1][j]=k.cost();q.add(k);
                    }
                }
            }
            return null;
        }

        private boolean parkingActive(ElapsedTime clock){
            return opModeIsActive()&&clock.seconds()<MAX_RUN_SEC&&poseValid;
        }
        private void planParkingReserve() {
            if(!poseValid)return;
            Route route=shortestRoute(poseX,poseY,poseH);
            // Allow extra time for braking, post-aim heading, and one replan.
            double minimumReserve = startWall == -side() ? 7.0 : 11.5;
            double reserve = route == null ? minimumReserve
                    : Math.max(minimumReserve, route.seconds+2.5);
            shootDeadline=MAX_RUN_SEC-Math.min(14.0,reserve);
        }

        private boolean parkFail(String why) {
            parkDetail = why;
            return false;
        }

        private void parkTelemetry(ElapsedTime clock, String phase, double error, double remaining) {
            telemetry.addData("State",phase);
            telemetry.addData("Parking result",parkingStatus);
            telemetry.addData("Parking detail",parkDetail);
            telemetry.addData("Park time remaining (s)","%.2f",MAX_RUN_SEC-clock.seconds());
            telemetry.addData("Estimated pose X/Y/H","%.2f / %.2f / %.1f",poseX,poseY,poseH);
            telemetry.addData("Parking target X/Y","%.2f / %.2f",parkX(),parkY());
            telemetry.addData("Parking turn error / distance","%.1f deg / %.2f in",error,remaining);
            telemetry.addData("Parking turn / drive power","%.2f / %.2f",parkTurnPower,parkDrivePower);
            telemetry.update();
        }

        private boolean turnForPark(double target,ElapsedTime clock) {
            double begin=clock.seconds(), bestError=Double.POSITIVE_INFINITY;
            double progressAt=begin, nextReport=0, floor=PARK_TURN_MIN;
            try {
                while(parkingActive(clock)&&clock.seconds()-begin<4.5){
                    if(!samplePose()) return parkFail("TURN: pose lost: "+poseFault);
                    if(!turnFits(poseX,poseY,poseH,target))
                        return parkFail("TURN: mapped clearance failed");
                    double error=wrap(target-poseH), mag=Math.abs(error);
                    if(mag<=2.5){
                        robot.stopDrive(); parkTurnPower=0; sleep(100);
                        if(!samplePose())return parkFail("TURN: pose lost after braking");
                        if(Math.abs(wrap(target-poseH))<=3.5)return true;
                        // Inertia moved us after braking. Use the live heading
                        // and correct rather than immediately aborting the park.
                        bestError=Double.POSITIVE_INFINITY;
                        progressAt=clock.seconds();
                        continue;
                    }
                    if(mag<bestError-0.55){bestError=mag;progressAt=clock.seconds();}
                    double idle=clock.seconds()-progressAt;
                    // Bounded static-friction compensation; never force a
                    // stalled robot indefinitely against an obstruction.
                    if(idle>1.0)return parkFail("TURN: no IMU progress at bounded power");
                    floor=Math.max(floor,idle>0.60?0.34:idle>0.30?0.29:PARK_TURN_MIN);
                    double power=Range.clip(mag*0.016,floor,PARK_TURN_MAX);
                    parkTurnPower=IMU_TURN_SIGN*Math.copySign(power,error);
                    robot.arcadeDrive(0,parkTurnPower);
                    if(clock.seconds()>=nextReport){
                        parkTelemetry(clock,"PARK TURNING",error,0);
                        nextReport=clock.seconds()+0.15;
                    }
                    sleep(15);
                }
                return parkFail(!poseValid?"TURN: invalid pose":!opModeIsActive()?"TURN: stopped":
                        clock.seconds()>=MAX_RUN_SEC?"TURN: autonomous time expired":"TURN: heading timeout");
            } finally {robot.stopDrive();parkTurnPower=0;samplePose();}
        }

        private boolean followParkLeg(Point target,ElapsedTime clock,boolean last) {
            Point from=new Point(poseX,poseY);
            double initial=distance(from,target);
            double tolerance=last?PARK_GOAL_TOL:PARK_WAYPOINT_TOL;
            if(initial<=tolerance)return true;
            double h=bearing(from,target);
            if(!turnForPark(h,clock))return false;
            double best=distance(new Point(poseX,poseY),target),progressAt=clock.seconds(),nextReport=0;
            double floor=PARK_DRIVE_MIN;
            try{
                while(parkingActive(clock)){
                    if(!samplePose())return parkFail("DRIVE: pose lost: "+poseFault);
                    Point here=new Point(poseX,poseY);
                    double remaining=distance(here,target);
                    if(remaining<=tolerance){
                        robot.stopDrive();parkDrivePower=0;sleep(100);
                        if(!samplePose())return parkFail("DRIVE: pose lost after braking");
                        if(distance(new Point(poseX,poseY),target)<=tolerance+0.4)return true;
                        // Give the caller a fresh coordinate replan, not a
                        // blind attempt to chase a waypoint we passed.
                        return parkFail("REPLAN: waypoint coasted past tolerance");
                    }
                    if(remaining<best-0.30){best=remaining;progressAt=clock.seconds();}
                    double idle=clock.seconds()-progressAt;
                    if(idle>1.0)return parkFail("DRIVE: no encoder progress");
                    double desired=bearing(here,target);
                    if(Math.abs(wrap(desired-h))>20 || !lineFits(here,target,desired))
                        return parkFail("REPLAN: corrected segment outside mapped clearance");
                    double error=wrap(desired-poseH);
                    if(!parkFits(poseX,poseY,extent(poseH)))
                        return parkFail("DRIVE: current pose outside mapped clearance");
                    if(Math.abs(error)>12)
                        return parkFail("REPLAN: heading drift exceeds steering correction");
                    floor=Math.max(floor,idle>0.60?0.34:idle>0.30?0.29:PARK_DRIVE_MIN);
                    double p=Range.clip(remaining*0.09,floor,PARK_DRIVE_MAX);
                    double look=Math.min(remaining+0.4,1.0+3.0*p);
                    double rad=Math.toRadians(poseH);
                    Point ahead=new Point(poseX+look*Math.cos(rad),poseY+look*Math.sin(rad));
                    if(!lineFits(here,ahead,poseH))
                        return parkFail("REPLAN: braking clearance along current heading");
                    parkDrivePower=p;
                    robot.arcadeDrive(p,IMU_TURN_SIGN*Range.clip(error*0.025,-0.18,0.18));
                    if(clock.seconds()>=nextReport){
                        parkTelemetry(clock,"PARK DRIVING",error,remaining);
                        nextReport=clock.seconds()+0.15;
                    }
                    sleep(15);
                }
                return parkFail(!poseValid?"DRIVE: invalid pose":!opModeIsActive()?"DRIVE: stopped":"DRIVE: autonomous time expired");
            }finally{robot.stopDrive();parkDrivePower=0;samplePose();}
        }

        private boolean parked() {
            // Target clear of wall, with positive measured footprint overlap of
            // its own 11 x 23 in loading zone (not just proximity to the tape).
            double e=extent(poseH), u=side()*poseX, v=-side()*poseY;
            return poseValid && Math.hypot(poseX-parkX(),poseY-parkY())<=PARK_GOAL_TOL+0.4
                    && parkFits(poseX,poseY,e) && u+ROBOT_HALF>59.67
                    && v+ROBOT_HALF>23.56 && v-ROBOT_HALF<46.56;
        }

        private void parkAfterShooting(ElapsedTime clock) {
            parkStartedAt=clock.seconds();
            try {
                stopMotionOnly();
                parkingStatus="PARK REQUESTED";
                parkDetail="Shooting finished; stopping transport and calculating route";
                parkTelemetry(clock,"PARK START",0,0);
                if(!opModeIsActive()) {parkingStatus="STOPPED";return;}
                if(!poseValid){parkingStatus="INVALID ESTIMATED POSE - NO PARK";parkDetail=poseFault;return;}
                sleep(120);
                if(!samplePose()){parkingStatus="POSE LOST - NO PARK";parkDetail=poseFault;return;}
                int recoveries=0;
                // Replan on geometric/heading errors only. Never retry a
                // stalled drive, invalid sensor, or a time-limit failure.
                for(int attempt=0;attempt<8&&parkingActive(clock);attempt++){
                    if(parked()){parkingStatus="PARKED (ESTIMATED POSE)";parkDetail="Reached loading zone";return;}
                    Route route=shortestRoute(poseX,poseY,poseH);
                    if(route==null||route.waypoints.isEmpty()){
                        parkingStatus="NO CLEAR MAPPED ROUTE";
                        parkDetail=!parkFits(poseX,poseY,extent(poseH))
                                ?"Current estimated footprint is outside clearance"
                                :"No collision-checked path from estimated pose";
                        return;
                    }
                    plannedParkInches=route.inches;
                    Point next=route.waypoints.get(0);
                    parkingStatus="PARKING - SHORTEST MAPPED PATH";
                    parkDetail="Following planned leg "+(parkLegs+1);
                    telemetry.addData("Parking route inches","%.1f",route.inches);
                    telemetry.addData("Parking next X/Y","%.2f / %.2f",next.x,next.y);
                    parkTelemetry(clock,"PARK ROUTE",0,route.inches);
                    if(!followParkLeg(next,clock,route.waypoints.size()==1)){
                        if(parkDetail.startsWith("REPLAN:") && recoveries<2 && parkingActive(clock)){
                            recoveries++;
                            parkTelemetry(clock,"PARK REPLANNING",0,0);
                            continue;
                        }
                        parkingStatus="PARK INCOMPLETE - "+parkDetail;return;
                    }
                    parkLegs++;
                }
                parkingStatus=parked()?"PARKED (ESTIMATED POSE)":"PARK TIME LIMIT / REPLAN LIMIT";
                if(parked())parkDetail="Reached loading zone";
            } finally {
                robot.stopDrive();
                parkEndedAt=clock.seconds();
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

        // Keep the first-shot lock as strict as V12; only tolerate the
        // observed 2571 RPM transient once initial feeding is established.
        private boolean transportRpmInBand(double value, boolean recovery) {
            return Double.isFinite(value) && value >= targetRpm-RPM_LOW_TOL
                    && value <= targetRpm+(recovery?RECOVERY_RPM_HIGH_TOL:RPM_HIGH_TOL);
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
                    samplePose();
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

            samplePose();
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
            telemetry.addData("Latest shooting cutoff (sec)", "%.2f", shootDeadline);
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
            telemetry.addData("Pollen sensor status", pollenSensorStatus);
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
            // the 1.5-degree tolerance, frame count and stationary IMU.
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
            double firstFeedAt = -1, sameReadingSince = start, readingAnchor = Double.NaN;
            timedVolley = sensor == null;
            pollenSensorStatus = timedVolley?"MISSING - BOUNDED TIMED FEED":"MONITORING PASSAGES";
            boolean feeding = false, intakeOn = false, volleyStarted = false, haveReading = false;
            double lastStamp = Double.NaN, lastNewStampTime = start;
            while (opModeIsActive() && clock.seconds() < shootDeadline
                    && clock.seconds()-start < FEED_TIMEOUT_SEC+CLEAR_FEED_SEC+FINAL_FLYWHEEL_SEC) {
                samplePose();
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
                boolean recovery = firstFeedAt >= 0 && now-firstFeedAt >= 1.0;
                boolean speedReady = transportRpmInBand(speed,recovery);
                // If the sensor stays near one reading despite commanded
                // feeding, mark it unreliable. Keep polling for real passages.
                boolean unchanged = haveReading && (Double.compare(cm,readingAnchor)==0
                        || (Double.isFinite(cm)&&Double.isFinite(readingAnchor)
                        && Math.abs(cm-readingAnchor)<=SENSOR_STUCK_SPAN_CM));
                if(!unchanged) {
                    sameReadingSince=now;
                    readingAnchor=cm;
                    haveReading=true;
                }
                if(!timedVolley && firstFeedAt>=0 && passageCount<TARGET_COUNT
                        && now-Math.max(sameReadingSince,firstFeedAt)>=SENSOR_STUCK_SEC) {
                    timedVolley=true;
                    pollenSensorStatus="UNCHANGING SENSOR - BOUNDED TIMED FEED";
                }

                // Count each debounced near-to-clear passage only once.
                if (sensor != null && passageCount < TARGET_COUNT
                        && counter.update(cm, now, feeding, lastFeedAt)) {
                    passageCount++;
                    pollenSensorStatus="REAL PASSAGE DETECTED";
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
                            && speedReady;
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
                if (timedVolley && firstFeedAt>=0 && now-firstFeedAt>=UNCONFIRMED_VOLLEY_SEC) {
                    finalStatus="TIMED PRELOAD ATTEMPT FINISHED - "+passageCount+"/3 SENSOR PASSAGES; VERIFY HIVE";
                    return;
                }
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
                    if (aim == null || now-lastNewStampTime > MAX_NEW_FRAME_GAP_SEC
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

                if (!speedReady) rpmSince = -1;
                else if (rpmSince < 0) rpmSince = now;

                if (now < clearUntil) {
                    robot.setIntake(0);
                    intakeOn = false;
                    feeding = speedReady;
                    robot.setFeeder(feeding ? RobotHardware.FEEDER_POWER : 0);
                    if (now >= nextReport) {
                        report("CLEARING POLLEN " + passageCount, aim, speed, cm);
                        nextReport = now+0.10;
                    }
                    sleep(10);
                    continue;
                }

                boolean enable = speedReady && now-rpmSince >= RPM_STABLE_SEC
                        && now >= nextFeed;
                if (enable != feeding) {
                    robot.setFeeder(enable ? RobotHardware.FEEDER_POWER : 0);
                    feeding = enable;
                    if (enable) {
                        feederSince = now;
                        if(firstFeedAt<0)firstFeedAt=now;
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
                    : (clock.seconds() >= shootDeadline && shootDeadline < MAX_RUN_SEC
                    ? "PARKING RESERVE - " : "TIME LIMIT - ")
                    + passageCount + "/" + TARGET_COUNT + " PASSAGES; VERIFY HIVE";
        }

        @Override public void runOpMode() {
            boolean initialized = false;
            ElapsedTime clock = null;
            try {
                robot.init(hardwareMap, false);
                initialized = true;
                stopMotionOnly();
                sensor = hardwareMap.tryGet(RevColorSensorV3.class, "pollenSensor");
                limelight = hardwareMap.get(Limelight3A.class, "limelight");
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(PIPELINE);
                limelight.start();

                while (!isStarted() && !isStopRequested()) {
                    Aim aim = readAim(0);
                    telemetry.addLine("Selected Autonomous: " + alliance + " HIVE");
                    telemetry.addLine("Load THREE pollen. Intake toward wall; launcher toward selected HIVE.");
                    telemetry.addLine("Keep Wall-E physically upright; servo control disabled here.");
                    telemetry.addLine("Keep the 6-inch retreat path and turning area clear.");
                    telemetry.addLine("No controller input: start coordinates are set by this OpMode.");
                    telemetry.addData("Start wall",startWall<0?"AUDIENCE":"SCORING");
                    telemetry.addData("Start center X/Y","%.2f / %.2f in",
                            side()*START_ABS_X, startWall*(FIELD_WALL-ROBOT_HALF));
                    telemetry.addData("Park target X/Y","%.2f / %.2f",parkX(),parkY());
                    telemetry.addLine("START: retreat, align, shoot three, then park.");
                    report(aim != null ? "READY - " + alliance + " HIVE VISIBLE" : "WAITING FOR " + alliance + " HIVE",
                            aim, rpm(), sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.CM));
                    sleep(40);
                }
                if (isStopRequested()) return;

                clock = new ElapsedTime();
                initializePose();
                if (!retreatFromPerimeter(clock)) {
                    finalStatus = isStopRequested() ? "STOPPED" : retreatStatus + " - NO SHOT";
                    return;
                }
                samplePose();
                planParkingReserve();
                // Start the original aiming window AFTER the retreat; reserve parking time.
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
                        && clock.seconds() < shootDeadline) {
                    samplePose();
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
                                        && clock.seconds() < shootDeadline) {
                                    stopTransport();
                                    robot.stopDrive();
                                    lockedGroup = 0;
                                    lock.reset();
                                    motion = new AlignmentMotion();
                                    rpmSince = -1;
                                    finalStatus = "REACQUIRING HIVE BEFORE FIRST FEED";
                                    continue;
                                }
                                // Preserve the result from the volley; parking has its own status.
                                parkAfterShooting(clock);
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
                // If aiming times out, try to earn PARK rather than idling.
                if(opModeIsActive())parkAfterShooting(clock);
            } catch (RuntimeException ex) {
                finalStatus = "ERROR: " + ex.getClass().getSimpleName() + ": " + ex.getMessage();
                if(parkStartedAt>=0) {
                    parkingStatus="PARK ERROR";
                    parkDetail=finalStatus;
                }
            } finally {
                try {
                    if (initialized) {
                        // Stop only these four mechanisms. No Wall-E commands.
                        stopMotionOnly();
                    }
                } finally {
                    try { if (limelight != null) limelight.stop(); }
                    finally {
                        // Keep the terminal result visible while stationary,
                        // rather than immediately allowing Driver Station to clear it.
                        do {
                            telemetry.addData("Final result", finalStatus);
                            telemetry.addData("Parking result",parkingStatus);
                            telemetry.addData("Parking detail",parkDetail);
                            telemetry.addData("Parking start / end (sec)","%.2f / %.2f",parkStartedAt,parkEndedAt);
                            telemetry.addData("Parking legs completed",parkLegs);
                            telemetry.addData("Pose fault",poseFault);
                            telemetry.addData("Latest shooting cutoff (sec)","%.2f",shootDeadline);
                            if(poseValid)telemetry.addData("Final pose X/Y/H","%.2f / %.2f / %.1f",poseX,poseY,poseH);
                            telemetry.addData("Parking target X/Y","%.2f / %.2f",parkX(),parkY());
                            telemetry.addData("Retreat inches", "%.2f / %.2f", retreatInches, RETREAT_IN);
                            telemetry.addData("Retreat result", retreatStatus);
                            telemetry.addData("Pollen sensor status",pollenSensorStatus);
                            telemetry.addData("Pollen passages", "%d / %d%s", passageCount, TARGET_COUNT,
                                    sensor == null ? " (sensor not mapped)" : "");
                            telemetry.update();
                            if(clock==null||!opModeIsActive()||clock.seconds()>=MAX_RUN_SEC)break;
                            sleep((long)Math.min(180,Math.max(1,(MAX_RUN_SEC-clock.seconds())*1000)));
                        } while(opModeIsActive());
                    }
                }
            }
        }
    }
}
