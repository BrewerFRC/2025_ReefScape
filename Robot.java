// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Optional;

import edu.wpi.first.wpilibj.DriverStation;
//import edu.wpi.first.util.sendable.SendableRegistry;
//import edu.wpi.first.wpilibj.AnalogInput;
//import edu.wpi.first.wpilibj.DigitalInput;
//import edu.wpi.first.wpilibj.AnalogInput;
//import edu.wpi.first.wpilibj.Encoder;
//import edu.wpi.first.wpilibj.GenericHID;
//import edu.wpi.first.wpilibj.PWM;
import edu.wpi.first.wpilibj.TimedRobot;
//import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.ADXL345_I2C.AllAxes;
import frc.robot.Auto.AutoMode;
//import edu.wpi.first.wpilibj.drive.DifferentialDrive;
//import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
//import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Auto.DriveStates;
import frc.robot.Auto.PlaceOneCoralStates;
import frc.robot.Elevator.States;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {
  public Swerve swerve = new Swerve();
  public Vision vision = new Vision();
  public CoralVision coralVision = new CoralVision();
  public Elevator elevator = new Elevator();
  public Arm arm = new Arm();
  public AlgaeArm algaearm = new AlgaeArm();
  public Intake intake = new Intake();
  //public Auto auto = new Auto(swerve, vision, elevator, arm, intake);
  public Auto auto = new Auto(swerve, vision, coralVision, elevator, arm, intake);
  //public frc.robot.SwerveModule swerveMod = new frc.robot.SwerveModule(null, 0, 0, 0, kDefaultPeriod);
  private final XboxController control = new XboxController(0);
  private final XboxController operator = new XboxController(1);
  private final XboxController goperator = new XboxController(3);
  //private final Encoder encoder = new Encoder(0, 1);
  //private final DigitalInput irsensor = new DigitalInput(9);
  //private final AnalogInput irsharp = new AnalogInput(3);
  public double targetHeight = 20; //was 40
  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  @Override
  public void robotInit() {
    //auto.generateTrajectory();
    swerve.init();
    swerve.poseReset();
    vision.init();
    coralVision.init();
    elevator.init();
    arm.init();
  }

  @Override
  public void robotPeriodic() {

  }

  @Override
  public void autonomousInit() {
    swerve.init();
    swerve.poseReset();
    //swerve.flipPose();
    intake.init();
    auto.init();
    arm.init();
    auto.placeOneCoralState=PlaceOneCoralStates.DRIVE_TO_REEF;
    auto.placeOneCoral();
    //auto.selectAuto = PLACE_ONE_CORAL;
    //auto.selectAuto(auto.AutoMode PLACE_ONE_CORAL);
    //auto.driveThrough(-75, 20, 270, 5, DriveStates.REEF_DRIVE);
  }

  @Override
  public void autonomousPeriodic() {
    intake.update();
    arm.update();
    auto.update();
    elevator.update();
    vision.update();
    coralVision.update();
    swerve.update();
    intake.debug();
  }

  @Override
  public void teleopInit() {
    auto.init();
    swerve.init();
    elevator.init();
    arm.init();
    algaearm.init();
  }

  @Override
  public void teleopPeriodic() { 

    // if (control.getAButtonPressed()){
    //   auto.trajectoryStart();
    // }    

    if(control.getBButtonPressed()){
      swerve.poseReset();
      //swerve.resetNav();
    }

    if(control.getXButtonPressed()){
      auto.driveToStation();
    }

    // Start button initiates a reef auto if one isn't already running
    if(control.getStartButtonPressed()){
      if (auto.autoDriveComplete()){
        auto.driveToBranch();
      }
    }

    if(control.getBackButtonPressed()) {
      auto.cancelDriveToBranch();
    }

    //Driver A button starts intake
    if(control.getRightBumperButtonPressed()){
      intake.startLoading();
    }

    if (operator.getPOV() == 90.0){
      auto.targetCoralRight();
    }
    
    if (operator.getPOV() == 270.0){
      auto.targetCoralLeft();
    }

    /* if (operator.getPOV() == 0.0){
      auto.selectAlgaeThree();
    }

    if (operator.getPOV() == 180.0){
      auto.selectAlgaeTwo();
    } */

    if(operator.getPOV() == 180){
      intake.targetCoralLevel(1);
      //auto.targetCoralLevel(1);
      elevator.moveToHeight(elevator.CORAL_ONE);
      arm.armDown();
    }

    if (operator.getAButtonPressed()){
      intake.targetCoralLevel(2);
      auto.targetCoralLevel(2);
    }
    
    if (operator.getBButtonPressed()){
      intake.targetCoralLevel(3);
      auto.targetCoralLevel(3);
    }
    
    if (operator.getYButtonPressed()){
      intake.targetCoralLevel(4);
      auto.targetCoralLevel(4);
    }

    //Operator algae
    if (operator.getLeftBumper()){
      algaearm.algaeArmOut();
    }
    if (operator.getRightBumperButton()){
      algaearm.algaeArmHome();
    }
    if (operator.getLeftTriggerAxis() > 0.7){
      algaearm.algaeArmIntake();
    }
    if (operator.getRightTriggerAxis() > 0.7){
      algaearm.algaeArmEject();
    }

    /*if(operator.getPOV() == 0){
      elevator.moveToHeight(elevator.CORAL_FOUR);
    }*/


    auto.debug();
    //if the auto is still running then call update
    if (!auto.autoDriveComplete()){
      auto.update();
    } else {     //Teleop drive now active
        double vyPct = -Common.deadzone(control.getLeftX(), 0.1);//Was .06
        double vxPct = -Common.deadzone(control.getLeftY(), 0.1);
        double vOPct = -Common.deadzone(control.getRightX(), 0.1);   //Radians per second for rotation
        //swerve.fieldOrientedDrive(vxPct, vyPct, vOPct);
        //if (vxPct != 0 || vyPct != 0 || vOPct != 0 || auto.trajectoryRunningFlag == false){
        if (vxPct != 0 || vyPct != 0 || vOPct != 0){
          //auto.trajectoryStop();
          //swerve.drive(vxPct, vyPct, vOPct);
          swerve.fieldOrientedDrive(vxPct, vyPct, vOPct);
        } else {
          swerve.fieldOrientedDrive(0, 0, 0);
        }
    } 

      //swerve.frontLeftModule.setVelocity(-control.getLeftY());
    

    
    //  swerve.frontLeftModule.setAngle(vO);
    //  swerve.frontRightModule.setAngle(vO);
    //  swerve.backLeftModule.setAngle(vO);
    //  swerve.backRightModule.setAngle(vO);

    //Elevator stuff
    /*if (operator.getLeftBumperButtonPressed()) {
      elevator.moveToHeight(2);
    }
    if(operator.getRightBumperButtonPressed()){
      elevator.moveToHeight(49);
    }*/
    if (operator.getStartButtonPressed()) { //&& elevator.state==States.HOLDING //Z change
      //elevator.state = States.HOMING;
      elevator.moveToHeight(0);
      //targetHeight = 0.0;
    }

    if(operator.getBackButtonPressed()){  //Not doing algae clear
      auto.toggleAlgaeClear();
    }

    if(operator.getXButtonPressed() && intake.isComplete()){  //&& elevator.state == States.HOLDING //Z Change
      elevator.moveToHeight(0);
      intake.startLoading();
    }

    double operatorRight = operator.getRightY();
			  if (Math.abs(operatorRight) > .2) {
			  	//userMove = true;
			  	elevator.joystickControl(operatorRight);
			  }

    if(control.getRightBumperPressed()){
      intake.startIntake();
    }

    if(control.getLeftBumperPressed()){
      intake.cancelIntake();
    }

    // if(control.getRightTriggerAxis() > 0.7){
    //   if(auto.coralLevelTarget==4 || intake.coralLevelTarget==4){
    //     intake.setMotor(.85f);
    //   } else {
    //     intake.setMotor(.7f);
    //   }
    // }
    if(control.getRightTriggerAxis()>0.7){
      intake.forceEjectCoral();
    }

    
    if(control.getLeftTriggerAxis()>0.7){
      intake.spinAlgaeMotor();
    }

    if (control.getYButtonPressed()){
      arm.armUp();
    }
    if (control.getAButtonPressed()){
      //elevator.moveToHeight(elevator.CORAL_TWO);
      //intake.targetCoralLevel(2);
      arm.armDown();
    }


    if (operator.getLeftBumperButton()){
      algaearm.moveAlgaeArmOut();
    }
    if (operator.getRightBumperButton()){
      algaearm.moveAlgaeArmHome();
    }
    if (operator.getLeftTriggerAxis() > 0.7){
      algaearm.algaeArmIntake();
    } else if (operator.getRightTriggerAxis() > 0.7){
      algaearm.algaeArmEject();
    } else {
      algaearm.algaeStop();
    }


    //Arm stuff
    /* 
    if(goperator.getPOV() == 0){
      arm.movePosition(arm.MAX_ANGLE);
    }

    if(goperator.getPOV() == 90){
      arm.movePosition(70);
    }

    if(goperator.getPOV() == 180){
      arm.movePosition(arm.MIN_ANGLE);
    } */

    intake.update();
    auto.update();
    swerve.update();
    //vision.update();
    elevator.update();
    arm.update();
    algaearm.update();
    //arm.debug();
    //arm.state = frc.robot.Arm.States.TEST;
    //arm.setArmPowerGTest(-goperator.getRightY()*0.4);
    //intake.setMotor(0.35f);
  } 
//swerey swere
  @Override
  public void disabledInit() {
    algaearm.init();
  }

  @Override
  public void disabledPeriodic() {
    //Auto setup
    if (operator.getPOV() == 90.0){
      auto.targetCoralRight();
    }
    
    if (operator.getPOV() == 270.0){
      auto.targetCoralLeft();
    }
    
    /* if (operator.getPOV() == 0.0){
      auto.selectAlgaeThree();
    }

    if (operator.getPOV() == 180.0){
      auto.selectAlgaeTwo();
    } */

    if (operator.getAButtonPressed()){
      intake.targetCoralLevel(2);
      auto.targetCoralLevel(2);
    }
    
    if (operator.getBButtonPressed()){
      intake.targetCoralLevel(3);
      auto.targetCoralLevel(3);
    }
    
    if (operator.getYButtonPressed()){
      intake.targetCoralLevel(4);
      auto.targetCoralLevel(4);
    }

    if (operator.getXButtonPressed()){
      auto.selectMid();
    }
    
    if(operator.getBackButtonPressed()){  //Not doing algae clear
      auto.toggleAlgaeClear();
    }

    if (operator.getLeftBumperPressed()){
      auto.selectLeft();
    }

    if (operator.getRightBumperPressed()){
      auto.selectRight();
    }

    if(operator.getLeftStickButtonPressed()){
      auto.selectAuto(AutoMode.PLACE_THREE_CORAL);
    }

    if(operator.getRightStickButtonPressed()){
      auto.selectAuto(AutoMode.PLACE_ONE_CORAL);
    }

    /*if(operator.getStartButtonPressed()){
      auto.toggleMidStation();
    }*/


    //Debug
    Common.dashNum("Robot: FL Swerve Angle", swerve.frontLeftModule.getAngle());
    Common.dashNum("Robot: FR Swerve Angle", swerve.frontRightModule.getAngle());
    Common.dashNum("Robot: BL Swerve Angle", swerve.backLeftModule.getAngle());
    Common.dashNum("Robot: BR Swerve Angle", swerve.backRightModule.getAngle());
    Common.dashNum("Robot: POV", control.getPOV());
    Common.dashStr("Rbot: Alliance color", DriverStation.getAlliance().toString());
    //Common.dashNum("auto: Coral level target", auto.getCoralLevelTarget());
    //Common.dashBool("auto: coralLeft?", auto.getCoralLeft());
    swerve.debug();
		//Common.dashBool("Robot: Limit switch pressed", elevator.atBottom());
    elevator.debug();
    elevator.update(); //Commented for debugging; Update after debugging.
    //arm.update();
    //arm.debug();
    auto.debug();
    coralVision.debug();
    intake.debug();
    algaearm.update();
    //arm.gTerm();
  }

  @Override
  public void testInit() {
/*    Common.debug("Rotational Calcs");
    Common.debug(auto.calcRotationalVel(100,10));
    Common.debug(auto.calcRotationalVel(50,10));
    Common.debug(auto.calcRotationalVel(100, -10));
    Common.debug(auto.calcRotationalVel(100,180)); 
    auto.driveThrough(100,100,100,0);
    auto.driveThrough(1000,0,0,0);
    auto.driveThrough(-100,-100,260,0);*/
    elevator.init();
    intake.init();
    arm.init();
    coralVision.init();
    swerve.init();
    swerve.poseReset();
    swerve.flipPose();
    auto.init();
    algaearm.init();
  }

  @Override
  public void testPeriodic() {
  	//intake.coralLevelTarget = 4;
  	//coralLevelTarget = 4;
    //auto.coralLevelTarget = 4;
  	//intake.forceEjectCoral();
    //elevator.moveToHeight(elevator.CORAL_THREE);
    //intake.update();
    //Common.dashNum("test intake motor", );
    //elevator.update();

    if(control.getPOV() == 0){
      elevator.moveToHeight(elevator.CORAL_FOUR);
      intake.targetCoralLevel(4);
    }
    if(control.getPOV() == 90){
      elevator.moveToHeight(elevator.CORAL_THREE);
      intake.targetCoralLevel(3);
    }
    if(control.getPOV() == 180){
      elevator.moveToHeight(elevator.CORAL_TWO);
      intake.targetCoralLevel(2);
    }
    if(control.getXButtonPressed()){
      elevator.home();
    }
    if (control.getBButtonPressed()){
      arm.armUp();
    }
    if (control.getAButtonPressed()){
      //elevator.moveToHeight(elevator.CORAL_TWO);
      //intake.targetCoralLevel(2);
      arm.armDown();
    }
    if(control.getRightTriggerAxis()>0.7){
      intake.forceEjectCoral();
    } 
    if(control.getLeftTriggerAxis()>0.7){
      intake.spinAlgaeMotor();
    }
    if(control.getLeftBumperButtonPressed()){
      intake.cancelIntake();
    }
    if(control.getStartButtonPressed()){
      if(auto.autoDriveComplete()){
        auto.driveToStation();
      }
    }
    if (operator.getLeftBumperButton()){
      algaearm.moveAlgaeArmOut();
    }
    if (operator.getRightBumperButton()){
      algaearm.moveAlgaeArmHome();
    }
    if (operator.getLeftTriggerAxis() > 0.7){
      algaearm.algaeArmIntake();
    } else if (operator.getRightTriggerAxis() > 0.7){
      algaearm.algaeArmEject();
    } else {
      algaearm.algaeStop();
    }
    /* if(control.getRightBumperButtonPressed()){
      auto.testDrive();
    } */
    intake.update();
    coralVision.update();
    elevator.update();
    arm.update();
    swerve.update();
    auto.update();
    algaearm.update();
  }

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {}
}
