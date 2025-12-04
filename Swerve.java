package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
//import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
//import edu.wpi.first.wpilibj.ADXRS450_Gyro;
//import edu.wpi.first.wpilibj.SPI;

//import com.kauailabs.navx.frc.*;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;


public class Swerve {
    //private final DoublePublisher gyroPub;
    private final StructArrayPublisher<SwerveModuleState> publisher;
    private ChassisSpeeds speeds = new ChassisSpeeds(0.0, 0.0, Math.PI);
    private double MAX_MODULE_VEL = 3; //3.5; //(3.7) This is the absolute maximum velocity that a module can drive in Meters/Second
    private double MAX_CHASSIS_VEL = MAX_MODULE_VEL; //Maximum speed chassis can move in either X or Y axis
    private double MAX_CHASSIS_ROT_VEL = 2*Math.PI;  //Revolutions per second in radians
    

    // 23 and 5/8 front to back
    // 21 and 5/8 right to left
    Translation2d frontLeftLocation = new Translation2d(0.22, 0.22);
    Translation2d frontRightLocation = new Translation2d(0.22, -0.22);
    Translation2d backLeftLocation = new Translation2d(-0.22, 0.22);
    Translation2d backRightLocation = new Translation2d(-0.22, -0.22);

    SwerveDriveKinematics kinematics = new SwerveDriveKinematics(frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);

    SwerveModuleState frontLeft;
    SwerveModuleState frontRight;
    SwerveModuleState backLeft;
    SwerveModuleState backRight;
    SwerveModuleState frontLeftOptimized;
    SwerveModuleState frontRightOptimized;
    SwerveModuleState backLeftOptimized;
    SwerveModuleState backRightOptimized;

    /*
    SwerveModule frontLeftModule = new SwerveModule("FL",Constants.DRIVE_FL, Constants.STEER_FL, Constants.CANCODER_FL, 1.7211);
    SwerveModule frontRightModule = new SwerveModule("FR",Constants.DRIVE_FR, Constants.STEER_FR, Constants.CANCODER_FR, 1.1152);
    SwerveModule backLeftModule = new SwerveModule("BL",Constants.DRIVE_BL, Constants.STEER_BL, Constants.CANCODER_BL, 1.8300);
    SwerveModule backRightModule = new SwerveModule("BR",Constants.DRIVE_BR, Constants.STEER_BR, Constants.CANCODER_BR, -1.8499);
    */
    SwerveModule frontLeftModule = new SwerveModule("FL",Constants.DRIVE_FL, Constants.STEER_FL, Constants.CANCODER_FL, -1.405126);
    SwerveModule frontRightModule = new SwerveModule("FR",Constants.DRIVE_FR, Constants.STEER_FR, Constants.CANCODER_FR, 1.164291);
    SwerveModule backLeftModule = new SwerveModule("BL",Constants.DRIVE_BL, Constants.STEER_BL, Constants.CANCODER_BL, -1.296214);
    SwerveModule backRightModule = new SwerveModule("BR",Constants.DRIVE_BR, Constants.STEER_BR, Constants.CANCODER_BR, -1.877592);
    private double currentXPercent = 0;
    private double currentXmps = 0;
    private double targetXmps = 0;
    private double targetYmps = 0;
    private double currentYPercent = 0;
    private double currentYmps = 0;
    SwerveDriveOdometry odometry;
    Pose2d pose;

    //private ADXRS450_Gyro gyro;
    private AHRS navx;

    public Swerve() {
        // Start publishing an array of module states with the "/SwerveStates" key
        publisher = NetworkTableInstance.getDefault().getStructArrayTopic("/SwerveStates", SwerveModuleState.struct).publish();
        //gyroPub = NetworkTableInstance.getDefault().getDoubleTopic("/robotgyro").publish();
        //gyro = new ADXRS450_Gyro();
        navx = new AHRS(NavXComType.kMXP_SPI);
        
        pose = new Pose2d(0, 0, new Rotation2d(0));
        odometry = new SwerveDriveOdometry(kinematics, navx.getRotation2d(),new SwerveModulePosition[] {
            frontLeftModule.getPosition(),
            frontRightModule.getPosition(),
            backLeftModule.getPosition(),
            backRightModule.getPosition()
        }, new Pose2d(0.0, 0.0, new Rotation2d()));

    }

    //Ensures the swerve drive is stopped. Does not change pose.
    public void init(){
        drive(0, 0, 0);
        
        frontLeftModule.setVelocity(0);
        frontRightModule.setVelocity(0);
        backLeftModule.setVelocity(0);
        backRightModule.setVelocity(0);

        //poseReset();
    }

    /*public void setpose(double x, double y, double heading) {
         pose = new Pose2d(x, y, new Rotation2d(heading));
    }

     public void resetGyro(){
        //gyro.reset();
        navx.zeroYaw();
    } */

    //Will reset robot's X,Y, and R pose to 0 and reset navx to 0
    //Intended for auto initialization only
    public void poseReset(){ 
        navx.reset();
        pose = new Pose2d(0, 0, new Rotation2d(0));
        odometry.resetPosition(
            navx.getRotation2d(), 
            new SwerveModulePosition[] 
                {
                frontLeftModule.getPosition(),
                frontRightModule.getPosition(),
                backLeftModule.getPosition(),
                backRightModule.getPosition() 
                }, 
            pose);
    }

    public void flipPose(){ 
        //navx.reset();
        pose = new Pose2d(0, 0, Rotation2d.fromDegrees(-179));
        odometry.resetPosition(
            navx.getRotation2d(), 
            new SwerveModulePosition[] 
                {
                frontLeftModule.getPosition(),
                frontRightModule.getPosition(),
                backLeftModule.getPosition(),
                backRightModule.getPosition() 
                }, 
            pose);
    }

    /* public void resetNav(){
        navx.reset();
        //navx.zeroYaw();
    }*/

    // Return robots current heading in degrees.
    // Values are -180 to 180 in a clockwise sense.
    public double getNavYaw(){
        return navx.getYaw();
    }

    // Returns robots current heading in radians.
    // Values are ???[ 0 to 2*PI ]???
    public double gyroRadians(){
        return (-(navx.getYaw()/180)*Math.PI);
    }

    // Not using
    public double getNavFusedHeading(){
        return navx.getFusedHeading();
    }

    // Use for joystick drive. Robot oriented.
    public void drive(double vxPct, double vyPct, double vOPct ){
        targetXmps = vxPct*MAX_CHASSIS_VEL;
        targetYmps = vyPct*MAX_CHASSIS_VEL;
        //Common.ramp(currentXPercent, vxPct, .1); 
        //Common.ramp(currentYPercent, vyPct, .1);
        currentXmps = Common.ramp(currentXmps, targetXmps, 0.1 );
        currentYmps = Common.ramp(currentYmps, targetYmps, 0.1);
        currentXPercent = currentXmps/MAX_CHASSIS_VEL;
        currentYPercent = currentYmps/MAX_CHASSIS_VEL;
        //speeds = new ChassisSpeeds(vxPct * MAX_CHASSIS_VEL, vyPct * MAX_CHASSIS_VEL, vOPct * MAX_CHASSIS_ROT_VEL);
        speeds = new ChassisSpeeds(currentXmps,currentYmps,vOPct * MAX_CHASSIS_ROT_VEL);

    }

    // Use for joystick drive.  Field oriented.
    public void fieldOrientedDrive(double vxPct, double vyPct, double vOPct){
        double targetXmps = vxPct*MAX_CHASSIS_VEL;
        double targetYmps = vyPct*MAX_CHASSIS_VEL;
        //Common.ramp(currentXPercent, vxPct, .05);
        //Common.ramp(currentYPercent, vyPct, .05);
        currentXmps = Common.ramp(currentXmps, targetXmps, 0.1);
        currentYmps = Common.ramp(currentYmps, targetYmps, 0.1);
        currentXPercent = currentXmps/MAX_CHASSIS_VEL;
        currentYPercent = currentYmps/MAX_CHASSIS_VEL;
        //speeds = ChassisSpeeds.fromFieldRelativeSpeeds(currentXPercent * MAX_CHASSIS_VEL, currentYPercent * MAX_CHASSIS_VEL, vOPct * MAX_CHASSIS_ROT_VEL, Rotation2d.fromRadians(gyroRadians()));
        speeds = ChassisSpeeds.fromFieldRelativeSpeeds(currentXmps,currentYmps,vOPct * MAX_CHASSIS_ROT_VEL,Rotation2d.fromRadians(gyroRadians()));
    }

    public void driveVelocity(double vxmps, double vymps, double vOmps){
        currentXmps = Common.ramp(currentXmps, vxmps, .1 );
        currentYmps = Common.ramp(currentYmps, vymps, .1 );
        currentXPercent = currentXmps/MAX_CHASSIS_VEL;
        currentYPercent = currentYmps/MAX_CHASSIS_VEL;
        speeds = new ChassisSpeeds(currentXmps, currentYmps, vOmps);
    }

    public void driveFieldOrientedVelocity(double vxmps, double vymps, double vOmps){
        currentXmps = Common.ramp(currentXmps, vxmps, .1);
        currentYmps = Common.ramp(currentYmps, vymps, .1 );
        currentXPercent = currentXmps/MAX_CHASSIS_VEL;
        currentYPercent = currentYmps/MAX_CHASSIS_VEL;
        speeds = ChassisSpeeds.fromFieldRelativeSpeeds(currentXmps, currentYmps, vOmps, Rotation2d.fromRadians(gyroRadians()));
    }

    private SwerveModuleState[] normalizeDriveVelocities(SwerveModuleState[] moduleStates) {
        // int module = 0;
        double largestVelocity = 0;
        // Find module with highest velocity
        for (int i = 0; i<=3; i++) {
            double v = Math.abs(moduleStates[i].speedMetersPerSecond);
            if (v > largestVelocity) {
                //module = i;
                largestVelocity = v;
            }
        }
        // If velocity is above max, determine what scaling factor should be applied to bring it down to Max.
        if (largestVelocity>MAX_MODULE_VEL) {
            double scale = 1.0 - ((largestVelocity - MAX_MODULE_VEL) / largestVelocity);
            for (int i=0; i<=3; i++) {
                moduleStates[i].speedMetersPerSecond = moduleStates[i].speedMetersPerSecond * scale;
            }
        }
        return moduleStates;
    }

    public void update(){
        SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds);

        moduleStates = normalizeDriveVelocities(moduleStates);
        
        frontLeft = moduleStates[0];
        frontRight = moduleStates[1];
        backLeft = moduleStates[2];
        backRight = moduleStates[3];

        //Optimize will determine quickest angle to turn module to and invert drive velocity if necessary.
        //frontLeftOptimized = SwerveModuleState.optimize(frontLeft, Rotation2d.fromDegrees(0));
//        frontRightOptimized = SwerveModuleState.optimize(frontRight, Rotation2d.fromDegrees(0));
//        backLeftOptimized = SwerveModuleState.optimize(backLeft, Rotation2d.fromDegrees(0));
//        backRightOptimized = SwerveModuleState.optimize(backRight, Rotation2d.fromDegrees(0));

        //2025 version of optimize.  Commented out because it causes 180 deg jumps in some cases.
        //frontLeft.optimize(Rotation2d.fromDegrees(0));
        //frontRight.optimize(Rotation2d.fromDegrees(0));
        //backLeft.optimize(Rotation2d.fromDegrees(0));
        //backRight.optimize(Rotation2d.fromDegrees(0));

        frontLeftModule.setAngle(frontLeft.angle.getRadians());
        frontRightModule.setAngle(frontRight.angle.getRadians());
        backLeftModule.setAngle(backLeft.angle.getRadians());
        backRightModule.setAngle(backRight.angle.getRadians());

        //double v = frontLeft.speedMetersPerSecond;
        //Common.debug(String.valueOf(v));
        frontLeftModule.setVelocity(frontLeft.speedMetersPerSecond);
        frontRightModule.setVelocity(frontRight.speedMetersPerSecond);
        backLeftModule.setVelocity(backLeft.speedMetersPerSecond);
        backRightModule.setVelocity(backRight.speedMetersPerSecond);

        frontLeftModule.update();
        frontRightModule.update();
        backLeftModule.update();
        backRightModule.update();

        pose = odometry.update(Rotation2d.fromRadians(gyroRadians()),
        new SwerveModulePosition[] {
          frontLeftModule.getPosition(), frontRightModule.getPosition(),
          backLeftModule.getPosition(), backRightModule.getPosition()
        });


        debug();

    }

    public void debug(){
        publisher.set(new SwerveModuleState[] {
            frontLeft,
            frontRight,
            backLeft,
            backRight
        });
        //gyroPub.set(gyroRadians());
        Common.dashNum("Swerve: Pose X", pose.getX());
        Common.dashNum("Swerve: Pose Y", pose.getY());
        Common.dashNum("Swerve: Pose radians", pose.getRotation().getRadians());
        Common.dashNum("Swerve: X Velocity %", currentXPercent);
        Common.dashNum("Swerve: Y Velocity m/s", currentYmps);
        Common.dashNum("Swerve: X Velocity m/s", currentXmps);
        Common.dashNum("Swerve: Y Velocity %", currentYPercent);
        Common.dashNum("Swerve: Navx Radians", gyroRadians());
        Common.dashNum("Swerve: NavX Yaw Signed Angle", navx.getYaw());
        Common.dashNum("Swerve: NavX Rot Degrees", navx.getAngle());
        //Common.dashNum("Original gyro", gyro.getAngle());
        //Common.dashNum("Navx Fuse", navx.getFusedHeading());
        //Common.dashNum("Swerve Rotational Velocity:",v)
    }

}
