package frc.robot;
/* This uses LimelightHelper library.  Download the Java file 
 * from https://github.com/LimelightVision/limelightlib-wpijava and include
 * in the class in your src\main robot project.
 */
public class CoralVision {
    private String NAME = "limelight-ob";  //Configured hostname of Limelight
    private double MAX_DRIVE_VEL = 3.0;//3.0;    // was 2.0
    private double MIN_DRIVE_VEL = .3;  //was .4, .5
    private double PID_DIST_MAX_VEL = 48.0; //was 40    //This is inches from target where PID will run at MAX DRIVE VEL.   was 65
    private double DRIVE_KP = MAX_DRIVE_VEL / PID_DIST_MAX_VEL;
    private double MIN_TARGET_DISTANCE = 2; //Was 15 //Target distance from target in inches
    private double lateralError, targetDist;
    private double aprilTagId;  // holds the id of the last seen april tag
    private double driveVel = 0.0;
    private double lateralVel = 0.0;
    private double yawVel = 0.0;

    public void init() {
        // Change the camera pose relative to robot center (x forward, y left, z up, degrees)
        LimelightHelpers.setCameraPose_RobotSpace(NAME, 
        0.0508,    // Forward offset (meters)
        0.0,    // Side offset (meters)
        0.9144,    // Height offset (meters)
        0.0,    // Roll (degrees)
        30.0,   // Pitch (degrees)
        0.0     // Yaw (degrees)
        );
    }

    public boolean hasTarget() {
        return LimelightHelpers.getTV(NAME);  // Do you have a valid target?
    }

    // Returns target area.  If no target, returns 0.
    public double targetArea() {
        if (hasTarget()) {
            return LimelightHelpers.getTA(NAME);
        } else {
            return 0;
        }
    }

    // Returns targetX angle in degrees from center.  Full FOV is 62.5 degrees.
    // Positive targetX indicates target is to the Right.
    // If no target, returns 0.
    public double targetX() {
        if (hasTarget()) {
            return LimelightHelpers.getTX(NAME);
        } else {
            return 0;
        }
    }

    // Returns targetYaw in degrees.
    // Positive targetYaw indicates camera is rotated counter-clockwise to target (rotate clockwise to correct).
    // If no target, returns 0.
    public double targetYaw() {
        if (hasTarget()) {
            return LimelightHelpers.getTargetPose_RobotSpace(NAME)[4];
        } else {
            return 0;
        }
    }

    public double aprilId(){  //returns the most recently detected april tag id
        return aprilTagId; 
    }

    // Returns the left/right offset from the center of the target. Left = positive Right = negative
    public double leftRightInches(){ 
        return lateralError;
    }

    // Returns distance to target as most recently calculated.
    // Returns 0 if not target in sight.
    public double targetDistance() {
        return targetDist;
    }

    //Is the robot in the minimum target distance during station drive
    public boolean atStationTarget (){
        if (targetDistance() >= 0 && targetDistance() <= MIN_TARGET_DISTANCE){
            return true;
        } else {
            return false;
        }
    }

    /* Interpolate distance to AprilTag target given target's percent of camera area (limelight's tA variable)
    Samples were taken using limelight and AprilTag at a variety of distances between 9" and 108".
    Arbitrary values were added for 0 and 200 inches to cover 0% to 100% of image area.
    This allow interpolation algorithm to work beyond the sampled measurements. 
    Measurments are made from the front of the bumper
    */
    private double calcDistance() {
        double[] xSample = { 0.0, 0.194, 0.210, 0.230, 0.254, 0.280, 0.331, 0.375, 0.433, 0.530, 0.621, 0.711, 0.85, 1.045, 1.272, 1.530, 2.074, 2.51, 2.685, 3.107, 3.5, 99};
        double[] ySample = { 108, 102, 96, 90, 84, 78, 72, 66, 61, 54, 48, 42, 36, 30, 24, 18, 12, 9, 5, 3, 0, 0};
        
        double x = targetArea();
        double y = 0;   //This will be the calculated distance

        if (x>0) {      //If a target is detected, then x will have a value greater than zero.
            int i;
            for (i = 0; i < xSample.length; i++) {
                if (xSample[i] >= x) {
                    break;
                }
            }

            // Save to x and y values before and at the index
            double x1 = xSample[i - 1];
            double x2 = xSample[i];
            double y1 = ySample[i - 1];
            double y2 = ySample[i];

            // Determine the percentage into the X range
            double xrange = (x2 - x1);
            double xpct = (x - x1) / xrange;

            // Interpolate that percentage into the Y range
            double yrange = (y2 - y1);
            y = yrange * xpct + y1;
        }
        return y;
    }

    // This is run every update cycle to update target metrics
    public double[] driveToTargetVelocities( ) {
        double result[] = new double [3];
        // Distance to target
        targetDist = calcDistance();
        if(hasTarget()){
            // Calculate the angle to target.
            double targetAngle = targetX() - targetYaw();
            // Calculate lateral error required to align to target
            lateralError = Math.sin(Math.toRadians(targetAngle)) * targetDist;
            // Calculate drive velocity to target based on PID.
            driveVel = targetDist * DRIVE_KP;
            if (driveVel > MAX_DRIVE_VEL) {
                driveVel = MAX_DRIVE_VEL;
            }
            if (driveVel < -MAX_DRIVE_VEL) {
                driveVel = -MAX_DRIVE_VEL;
            }
            // Calculate how long it will take to drive to target in seconds
            double driveTime = targetDist / driveVel;
            // Calculate the velocity required to correct lateral error, within the driveTime.
            lateralVel = lateralError / driveTime * 1.5;
            // Calculate the rotational velocity required to correct yaw error, within the driveTime.
            yawVel = targetYaw() / driveTime;
            // Obtain april tag id
            aprilTagId = LimelightHelpers.getFiducialID(NAME);
        }

        //
        if (targetDist > MIN_TARGET_DISTANCE) {
            if(driveVel < MIN_DRIVE_VEL){
                driveVel = MIN_DRIVE_VEL;
            }
            driveVel = -driveVel;
            //lateralVel = -lateralVel;
            yawVel = -yawVel;

            result[0] = driveVel;
            result[1] = lateralVel; //This makes movements to the right negative to match kinematics
            result[2] = yawVel; //This makes rotation negative to match kinematics. (Clockwise = negative radians)
        } else {
            driveVel = 0;
            lateralVel = 0;
            yawVel = 0;

            result[0] = 0;
            result[1] = 0;
            result[2] = 0;
        }
        return result;        
    }

    public void update(){
        driveToTargetVelocities();
        debug();
        
    }
    public void debug(){
        Common.dashNum("Coral Vision: TargetX [deg]", targetX());
        Common.dashNum("Coral Vision: Target Yaw [deg]", targetYaw());
        Common.dashNum("Coral Vision: Target Distance [estimate]", calcDistance());
        Common.dashNum("Coral Vision: Target Area [%]", targetArea());
        Common.dashNum("Coral Vision: Lateral Error [inches]", lateralError);
        Common.dashNum("Coral Vision: Target Drive Velocity", driveVel);
        Common.dashNum("Coral Vision: Target Lateral Velocity", lateralVel);
        Common.dashNum("Coral Vision: Target Yaw Velocity", yawVel);
    }

}
