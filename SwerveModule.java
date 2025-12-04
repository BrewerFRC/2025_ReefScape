package frc.robot;

// Rev Robotics Vendor Library:  https://software-metadata.revrobotics.com/REVLib-2024.json
// CTRE Vendor Library:  https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2024-latest.json
//import com.revrobotics.CANSparkMax; //2024 Library
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import com.revrobotics.RelativeEncoder;
//import com.revrobotics.servohub.ServoHub.ResetMode;
//import com.revrobotics.SparkPIDController; //2024 Library
import com.revrobotics.spark.SparkClosedLoopController;
import com.ctre.phoenix6.hardware.CANcoder;
//import com.revrobotics.CANSparkBase; //2024 Library
import com.revrobotics.spark.SparkBase;
//import com.revrobotics.CANSparkLowLevel; //2024 Library
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
//import com.ctre.phoenix6.signals.AbsoluteSensorRangeValue; //2024 Library
//import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;


public class SwerveModule {
    //private CANSparkMax drive, steer; //2024 Library
    private SparkMax drive, steer;
    private RelativeEncoder driveEncoder;
    private SparkMaxConfig driveconfig;
    //private SparkPIDController drivePID; //2024 Library
    private SparkClosedLoopController drivePID;
    private CANcoder steerEncoder;
    private String name;
    private double steerOffset;    //Offset in radians, to have steering point directly ahead.
    private double steerPower;
    private PIDController steerPID;
    private double kP_STEER = 0.38, kI_STEER = 0, kD_STEER = 0.005;
    //private double kP_DRIVE = 6e-5, kI_DRIVE = 0, kD_DRIVE = 0, kFF_DRIVE = 0.000015;
    private double kP_DRIVE = 0.07685, kI_DRIVE = 0, kD_DRIVE = 0, kFF_DRIVE = 0.26129;
    //private double MAX_VEL_DRIVE = 3.713;  //Meters per second
    private double WHEEL_CIRCUMFERENCE = 3.8 * Math.PI * 0.0254;  //Wheel diameter x PI converted to meters
    private double GEAR_RATIO = 8.16;   // One wheel rotation equal 8.16 motor rotations
    private double METERS_PER_MOTOR_ROTATION = WHEEL_CIRCUMFERENCE / GEAR_RATIO;
    private double VEL_CONVERSION_FACTOR = METERS_PER_MOTOR_ROTATION / 60;   //Convert native RPM to Meters per Second
    private boolean ENABLE_PID_TUNING = false;
    private double targetMetersPerSecond;

    public SwerveModule(String shortName, int driveCAN, int steerCAN, int encoderCAN, double steerOffset) {
        name = shortName;
        //drive = new CANSparkMax(driveCAN, CANSparkLowLevel.MotorType.kBrushless); //2024 Library
        //drive = new SparkMax(driveCAN, MotorType.kBrushless);
        //drive.restoreFactoryDefaults(); //2024 Library
        //drive.setIdleMode(CANSparkBase.IdleMode.kBrake);
        //drive.setInverted(true);
        driveconfig = new SparkMaxConfig();
        driveconfig.inverted(true);
        driveconfig.idleMode(IdleMode.kBrake);
        driveconfig.encoder.velocityConversionFactor(VEL_CONVERSION_FACTOR); 
        driveconfig.closedLoop.pidf(kP_DRIVE, kI_DRIVE, kD_DRIVE, kFF_DRIVE);
        drive = new SparkMax(driveCAN, MotorType.kBrushless);
        drive.configure(driveconfig,SparkBase.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters); //kResetSafeParameters does the restoreFactoryDefaults

        driveEncoder = drive.getEncoder();
        //driveEncoder.setVelocityConversionFactor(VEL_CONVERSION_FACTOR); //2024 Library. See above for current implementation.

        //drivePID = drive.getPIDController(); 2024 Library
        drivePID = drive.getClosedLoopController();
        //drivePID.setP(kP_DRIVE); //2024 Library See above for current implementation
        //drivePID.setI(kI_DRIVE); //2024 Library See above for current implementation
        //drivePID.setD(kD_DRIVE); //2024 Library See above for current implementation
        //drivePID.setFF(kFF_DRIVE); //2024 Library See above for current implementation

        //steer = new CANSparkMax(steerCAN, CANSparkLowLevel.MotorType.kBrushless); //2024 Library
        steer = new SparkMax(steerCAN, MotorType.kBrushless);
        //steer.setIdleMode(CANSparkBase.IdleMode.kBrake);
        SparkMaxConfig steerconfig = new SparkMaxConfig();
        steerconfig.idleMode(IdleMode.kBrake);

        steerEncoder = new CANcoder(encoderCAN);
        steerPID = new PIDController(kP_STEER, kI_STEER, kD_STEER);
        steerPID.enableContinuousInput(-Math.PI, Math.PI);
        this.steerOffset = steerOffset;
        var canCoderConfig = new CANcoderConfiguration();  //Get a default CANCoder config
        //canCoderConfig.MagnetSensor.withAbsoluteSensorRange(null);  //Set to absolute encoding with standard range (+/- 0.5 for full rotation) //2024 Library
        canCoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;

        if (ENABLE_PID_TUNING) {
            Common.dashNum(name + ": Steer kD", kD_STEER);
            Common.dashNum(name + ": Steer kP", kP_STEER);
            Common.dashNum(name + ": Steer kI", kI_STEER);
            Common.dashNum(name + ": Drive kD", kD_DRIVE);
            Common.dashNum(name + ": Drive kP", kP_DRIVE);
            Common.dashNum(name + ": Drive kI", kI_DRIVE);
            Common.dashNum(name + ": Drive kFF", kFF_DRIVE);
        }
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(driveEncoder.getPosition()*METERS_PER_MOTOR_ROTATION, Rotation2d.fromRadians(getAngle()));
    }

    public void init(){
        steerPID.reset();
    }

    // Set steer angle PID target, in radians.
    public void setAngle(double radians){
        steerPID.setSetpoint(radians);
    }

    public double getVelocity() {
        return driveEncoder.getVelocity();
    }

    public void setVelocity(double metersPerSecond){
        //velocity = velocity * maxRPM_DRIVE;

        targetMetersPerSecond = metersPerSecond;
        drivePID.setReference(targetMetersPerSecond, SparkMax.ControlType.kVelocity);
    }

    //Steering angle in radians, adjusted for offset.  Return range is +/-PI.
    public double getAngle(){
        var encoderDataStream = steerEncoder.getAbsolutePosition();  //Note: This returns a set of vaules for the encoder
        double eAngleInRadians = encoderDataStream.getValueAsDouble() * 2 * Math.PI;  // Ecoder position is a vaule between +/-0.5.  Convert to +/-PI for radians.
        double cAngleInRadians = eAngleInRadians - steerOffset;  //Our calculated angle adjusts for offset radians.
        if (steerOffset >= 0) {  //For positive offsets, negative encoder readings wrap into positive readings, and must be handled 
            if (eAngleInRadians <= (-Math.PI + steerOffset)) {  // 
                cAngleInRadians = 2 * Math.PI + cAngleInRadians;
            }
        }
        if (steerOffset < 0) {  //For negative offsets, positive encoder readings wrap into negative readings, and must be handled
            if (eAngleInRadians >= (Math.PI + steerOffset)) {  // 
                cAngleInRadians = -2 * Math.PI + cAngleInRadians;        
            }
        }
        return cAngleInRadians;
    }

    //Steering angle in degress, adjusted for offset.  Return range is +/-180.
    public double getAngleinDegrees(){
        return getAngle()*180/Math.PI;
    }

    //Update PIDs and power the motors.  Call each robot cycle.
    public void update(){
        steerPower = steerPID.calculate(getAngle());
        steerPower = Common.constrain(steerPower, -1, 1);
        steer.set(steerPower);
        //debug();
    }

    private void debug(){
        Common.dashNum(name + ": Steer Angle (deg)", getAngle()*180/Math.PI);
        Common.dashNum(name + ": Steer Angle (rad)", getAngle());
        Common.dashNum(name + ": Target Angle", steerPID.getSetpoint()*180/Math.PI);
        Common.dashNum(name + ": Steer Power", steerPower);
        Common.dashNum(name + ": Drive velocity", getVelocity());
        Common.dashNum(name + ": Target Velocity", targetMetersPerSecond);
        
        
        if (ENABLE_PID_TUNING) {
            kP_STEER = Common.getDashNum(name + ": Steer kP",kP_STEER);
            kI_STEER = Common.getDashNum(name + ": Steer kI",kI_STEER);
            kD_STEER = Common.getDashNum(name + ": Steer kD",kD_STEER);
            steerPID.setP(kP_STEER);
            steerPID.setI(kI_STEER);
            steerPID.setD(kD_STEER);

            kP_DRIVE = Common.getDashNum(name + ": Drive kP",kP_DRIVE);
            kD_DRIVE = Common.getDashNum(name + ": Drive kD",kD_DRIVE);
            kI_DRIVE = Common.getDashNum(name + ": Drive kI",kI_DRIVE);
            kFF_DRIVE = Common.getDashNum(name + ": Drive kFF",kFF_DRIVE);
            driveconfig.closedLoop.pidf(kP_DRIVE, kI_DRIVE, kD_DRIVE, kFF_DRIVE);
            drive.configure(driveconfig,SparkBase.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

// 2024 code
//            drivePID.setI(kI_DRIVE);
//            drivePID.setD(kD_DRIVE);
//            drivePID.setP(kP_DRIVE);
//            drivePID.setFF(kFF_DRIVE);
        }
   }
}
