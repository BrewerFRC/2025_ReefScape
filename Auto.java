package frc.robot;

import java.util.Optional;

//import org.opencv.core.Mat;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class Auto {
    Swerve swerve;
    Vision vision;
    CoralVision coralVision;
    Elevator elevator;
    Arm arm;
    Intake intake;

    // These variables support automated drive.
    double targetDist, targetVelX, targetVelY, targetVelR, targetHeading, rotateDelayInches, inchesTraveled;
    Pose2d startingPose;
    DriveStates nextState;
    private double AUTO_VELOCTIY = 1.0;//2.5;  //Was .5  // The velocity the robot is moving in auto, x meters/second, was 2
    private double MULTI_AUTO_VELOCITY = 2.5;
    private double SLIDE_VELOCTIY = 0.25;    // The velocity the robot is moving in auto left to right, x meters/second
    private double SLIDE_INCHES = 7.5;  //was 6.5 (Inches needed to slide over to a reef branch if robot is lined up perfectly with center of a reef wall
    private double SAFE_SLIDE_INCHES = 2;
    public int coralLevelTarget = 1;
    private double elevatorLevelTarget = 1; //Height elevator will travel during auto


    public static enum DriveStates {
        STOPPED,            // Not currently driving
        DRIVE_THROUGH,      // Drive robot relatively based on X, Y and Heading.  Transistions to REEF or STATION drive when done
        DRIVE_X,
        DRIVE_Y,
        REEF_DRIVE,         // Use Vision tracking to drive to nearest REEF target
        STATION_DRIVE,       // Use Vision tracking to drive to loading station
        //DRIVING,
       // APPROACH,
        SLIDE_LEFT,
        SLIDE_RIGHT,
        AT_LEFT,
        AT_RIGHT;
    }

    public enum AutoMode{
        PLACE_ONE_CORAL,
        PLACE_THREE_CORAL;
    }


    public enum TelopCoralStates {
        RAISE_ELEVATOR,
        LOWER_ARM,
        EJECT_CORAL,
        MOVE_ELEVATOR_TO_ALGAE,
        MOVE_ELEVATOR_PAST_ALGAE,
        BACK_UP,
        RAISE_ARM,
        LOWER_ELEVATOR_TO_LOAD,
        COMPLETE
    }

    public enum PlaceOneCoralStates{    //Places one coral and drives to station
        DRIVE_TO_REEF,
        LINE_UP,
        LOWER_ARM,
        PLACE,
        RAISE_ARM,
        MOVE_ELEVATOR_TO_ALGAE,
        MOVE_ELEVATOR_PAST_ALGAE,
        BACK_UP,
        LOWER_ELEVATOR_TO_LOAD,
        DRIVE_TO_STATION,
        PICK_UP,
        COMPLETE;
    }

    public enum PlaceThreeCoralStates{
        DRIVE_TO_REEF_ONE,
        LINE_UP_ONE,
        LOWER_ARM_ONE,
        PLACE_ONE,
        RAISE_ARM_ONE,
        LOWER_ELEVATOR_TO_LOAD_ONE,
        DRIVE_TO_STATION_ONE,
        PICK_UP_ONE,
        DRIVE_TO_REEF_TWO,
        LINE_UP_TWO,
        LOWER_ARM_TWO,
        PLACE_TWO,
        RAISE_ARM_TWO,
        LOWER_ELEVATOR_TO_LOAD_TWO,
        DRIVE_TO_STATION_TWO,
        PICK_UP_TWO,
        DRIVE_TO_REEF_THREE,
        LINE_UP_THREE,
        PLACE_THREE,
        COMPLETE;
    }

    public enum RobotPos{
        LEFT,
        MID,
        RIGHT;
    }

    /* public enum AlgaeTargets{
        LEVEL_TWO,
        LEVEL_THREE;
    } */

    private DriveStates driveState = DriveStates.STOPPED;
    public AutoMode autoMode = AutoMode.PLACE_ONE_CORAL;
    public TelopCoralStates teleopCoralState = TelopCoralStates.COMPLETE;
    public PlaceOneCoralStates placeOneCoralState = PlaceOneCoralStates.DRIVE_TO_REEF;
    private PlaceThreeCoralStates placeThreeCoralState = PlaceThreeCoralStates.DRIVE_TO_REEF_ONE;
    private RobotPos robotPos = RobotPos.MID;
    private int algaeTarget = 0;
    private boolean coralLeft = false;
    private boolean midStation = false;
    private boolean algaeClear = true;
    private long startTime = 0;

    //public Auto(Swerve swerve, Vision vision, Elevator elevator, Arm arm, Intake intake){
        public Auto(Swerve swerve, Vision vision, CoralVision coralVision, Elevator elevator, Arm arm, Intake intake){
        this.swerve = swerve;
        this.vision = vision;
        this.coralVision = coralVision;
        this.elevator = elevator;
        this.arm = arm;
        this.intake = intake;
    }

    public void init(){
        driveState = DriveStates.STOPPED;
        teleopCoralState = TelopCoralStates.COMPLETE;
        placeOneCoralState = PlaceOneCoralStates.DRIVE_TO_REEF;
        placeThreeCoralState = PlaceThreeCoralStates.DRIVE_TO_REEF_ONE; //PlaceThreeCoralStates.DRIVE_TO_REEF_ONE;
    }

    public void selectAuto(AutoMode autoMode){
        this.autoMode = autoMode;
    }

    public void selectLeft(){
        robotPos = RobotPos.LEFT;
    }

    public void selectRight(){
        robotPos = RobotPos.RIGHT;
    }

    public void selectMid(){
        robotPos = RobotPos.MID;
    }

    /* public void selectAlgaeTwo(){
        algaeClear = true;
        algaeTarget = AlgaeTargets.LEVEL_TWO;
    }

    public void selectAlgaeThree(){
        algaeClear = true;
        algaeTarget = AlgaeTargets.LEVEL_THREE;
    } */

    //Return Level where algae is
    public int getAlgaeHeight(){
        if(vision.aprilId() >= 6 && vision.aprilId() <= 11){  //If alliance is red
            if(vision.aprilId() % 2 == 0){  //If it is an even tag Id
                return 2;
            } else {
                return 3;
            }
        } else if(vision.aprilId() >= 17 && vision.aprilId() <= 22){    //If alliance is blue
            if(vision.aprilId() % 2 == 0){
                return 3;
            } else {
                return 2;
            }
        } else {    //If no april tag on reef is seen
            return 0;
        }
    }

    // Converts inches to meters
    private double inchesToMeters(double inches){
        return inches / 39.37;
    }

    // Converts meters to inches
    private double metersToInches(double meters){
        return meters * 39.37;
    }

    // Convert a heading in degrees (0 to 360) to signed angle (-180 to 180).
    private double signedAngle(double degrees) {
        double angle;
        if (degrees <= 180) {
            angle = degrees;
        } else {
            angle = -(360 - degrees);
        }
        return angle;
    }

    // Derive rotational velocity required to meet a desired heading, over a known distance.
    // Uses gyro to get current robot heading and assumes robot is traveling at AUTO_VELOCITY.
    // Provide heading as 0 to 360. Zero is assumed to be straight down the field.
    public double calcRotationalVel(double inches, double headingDegrees){
        double targetAngle = signedAngle(headingDegrees);
        double currentAngle = signedAngle(swerve.getNavYaw()); // Get current robot heading from gyro
        //double angleError = currentAngle - targetAngle;  //This is the number of degrees we need to rotate (+ = for counterClockwise rotation) 
        double angleError = targetAngle - currentAngle;
        if(angleError > 180){
            angleError = -(angleError - 360);
        } else if(angleError < -180){
            angleError = -(angleError + 360);
        } else {
            angleError = -angleError;
        }
        double completionInches = inches * 0.7; // Our goal is to complete the rotation at 70% of the travel distance.
        double meters = inchesToMeters(completionInches);
        double travelTime = 0.0;
        if(autoMode == AutoMode.PLACE_ONE_CORAL){   //Z Change, was only AUTO_VELOCITY
            travelTime = meters / AUTO_VELOCTIY;  //Will be in meters per second
        } else {
            travelTime = meters / MULTI_AUTO_VELOCITY;
        }
        double radiansPerSec = Math.toRadians(angleError) / travelTime;  //.75 added for auto test
        //System.out.printf("current angle %.2f   angleError %.2f   meters %.2f   travelTime  %.2f", currentAngle, angleError, meters, travelTime);
        return radiansPerSec;
    }

    //Calculates distance between given points
    private double distance (double x1, double y1, double x2, double y2){
        //System.out.printf("x1  %.2f | y1  %.2f | x2  %.2f | y2  %.2f%n", x1, y1, x2, y2);
        return Math.sqrt((Math.pow((x2 - x1),2)) + (Math.pow((y2 - y1),2)));
    }

    /*
     * Initiate an automated drive that moves in field oriented.
     * The robot can be rotated during the drive to a desired absolute heading in degrees.
     */
    public void driveThrough(double inchesX, double inchesY, double headingDegrees, double rotateDelayInches, DriveStates nextState){
        startingPose = swerve.pose;
        //System.out.print(startingPose);
//        double X1 = metersToInches(startingPose.getX());
//        double Y1 = metersToInches(startingPose.getY());
        targetDist = distance(0, 0, inchesX, inchesY);  //Calculates how many inches from current position we need to travel
        // Calculate drive velocities
        double travelAngle = Math.atan2(inchesY, inchesX); // This will calculate angle in radians
        if(autoMode == AutoMode.PLACE_ONE_CORAL){   //Z Change, Was only AUTO_VELOCITY
            targetVelX = Math.cos(travelAngle) * AUTO_VELOCTIY;
            targetVelY = Math.sin(travelAngle) * AUTO_VELOCTIY;
        } else {
            targetVelX = Math.cos(travelAngle) * MULTI_AUTO_VELOCITY;
            targetVelY = Math.sin(travelAngle) * MULTI_AUTO_VELOCITY;
        }
        // Preserve rotational values for Update method
        targetHeading = headingDegrees;
        this.rotateDelayInches = rotateDelayInches;
        this.nextState = nextState;
        //
        inchesTraveled = 0.0;
        driveState = DriveStates.DRIVE_THROUGH;

        //System.out.printf("targetDistance: %.2f | travelAngle: %.2f | tvelX: %.2f | tvelY %.2f%n", targetDist, travelAngle, targetVelX, targetVelY);
    }

    //Perform a robot relative drive in the x-axis
    //Positive values mean forward drive
    public void driveX(double xInches){
        startingPose = swerve.pose;
        inchesTraveled = 0;
        targetDist = Math.abs(xInches);
        if(xInches > 0){    //Z changes
            if(placeThreeCoralState == PlaceThreeCoralStates.LOWER_ARM_ONE || placeThreeCoralState == PlaceThreeCoralStates.LOWER_ELEVATOR_TO_LOAD_ONE){    //z
                targetVelX = .5;    //Z
            } else {
                targetVelX = MULTI_AUTO_VELOCITY;   //Z Change, Was AUTO_VELOCITY
            }
            //targetVelX = .5;
        } else if(xInches < 0){
            if(placeThreeCoralState == PlaceThreeCoralStates.LOWER_ARM_ONE || placeThreeCoralState == PlaceThreeCoralStates.LOWER_ELEVATOR_TO_LOAD_ONE){    //Z
                targetVelX = -.5;   //Z
            } else {
                targetVelX = -MULTI_AUTO_VELOCITY;   //Z Change, Was AUTO_VELOCITY
            }
            //targetVelX = -MULTI_AUTO_VELOCITY;  //Was AUTO_VELOCITY
        } else {
            targetVelX = 0;
        }
        targetVelY = 0;
        targetVelR = 0;
        driveState = DriveStates.DRIVE_X;
    }

    public void driveY(double yInches, double headingDegrees, double rotateDelayInches){
        startingPose = swerve.pose;
        inchesTraveled = 0;
        targetDist = Math.abs(yInches);
        if(yInches > 0){
            targetVelY = AUTO_VELOCTIY;
        } else if(yInches < 0){
            targetVelY = -AUTO_VELOCTIY;
        } else {
            targetVelY = 0;
        }
        targetVelX = 0;
        targetVelR = 0;
        targetHeading = headingDegrees;
        this.rotateDelayInches = rotateDelayInches;
        driveState = DriveStates.DRIVE_Y;
    }

    public void targetCoralLeft(){
        coralLeft = true;
    }

    public void targetCoralRight(){
        coralLeft = false;
    }

    public void toggleAlgaeClear(){
        algaeClear = !algaeClear;
    }

    public void toggleMidStation(){
        midStation = !midStation;
    }

    public void targetCoralLevel(int level){
        if(level == 1){
            coralLevelTarget = 1;
            elevatorLevelTarget = elevator.CORAL_ONE;
        } else if(level == 2){
            coralLevelTarget = 2;
            elevatorLevelTarget = elevator.CORAL_TWO;
        } else if(level == 3){
            coralLevelTarget = 3;
            elevatorLevelTarget = elevator.CORAL_THREE;
        } else{
            coralLevelTarget = 4;
            elevatorLevelTarget = elevator.CORAL_FOUR;
        }
    }

    //for disabled debug
    public boolean getCoralLeft(){
        return coralLeft;
    }

    public int getCoralLevelTarget(){
        return coralLevelTarget;
    }
    //Used to slide to the right/left 
    //Robot relative
    //Positive inches means left, negative right
    public void slideLeftRight(double inches){
        if (driveState != DriveStates.SLIDE_LEFT || driveState != DriveStates.SLIDE_RIGHT) {
            startingPose = swerve.pose;
            targetDist = inches;
            inchesTraveled = 0.0;
            if(inches > 0){
                driveState = DriveStates.SLIDE_LEFT;
            } else {
                driveState = DriveStates.SLIDE_RIGHT;
            }
        }
    }


    public boolean autoDriveComplete(){
        if(driveState == DriveStates.STOPPED || driveState == DriveStates.AT_LEFT || driveState == DriveStates.AT_RIGHT){
            return true;
        } else {
            return false;
        }
    }


    //Used to initiate a drive to place coral. Sets robot into Approach state.
    public void driveToBranch(){
        if(autoDriveComplete()){
            driveState = DriveStates.REEF_DRIVE;
            teleopCoralState = TelopCoralStates.RAISE_ELEVATOR;
        }
    }

    public void cancelDriveToBranch() {
        driveState = DriveStates.STOPPED;
        teleopCoralState = TelopCoralStates.COMPLETE;
    }

    public void driveToStation(){
        driveState = DriveStates.STATION_DRIVE;
    }

    public void testDrive(){
        driveThrough(-20, 0, -180, 0, driveState.STOPPED);
    }

    public void teleopCoral(){
        switch(teleopCoralState){

            case RAISE_ELEVATOR:   //As robot lines up to coral, begin elevator and arm movements
            if(driveState == DriveStates.SLIDE_LEFT || driveState == DriveStates.SLIDE_RIGHT){
                elevator.moveToHeight(elevatorLevelTarget);
                //arm.movePosition(arm.MAX_ANGLE);
                teleopCoralState = TelopCoralStates.LOWER_ARM;
                Common.debug("Auto: state = LOWER_ARM");
            }
            break;

            case LOWER_ARM:
                double inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(elevator.armCanLower() && inchesRemaining < SAFE_SLIDE_INCHES){
                    arm.armDown();
                    teleopCoralState = TelopCoralStates.EJECT_CORAL;
                    Common.debug("Auto: state = EJECT_CORAL");
                }
                Common.dashNum("Auto: InchesRemaining", inchesRemaining);
            break;

            case EJECT_CORAL: //Place coral when everything is at the right position
            //if((driveState == DriveStates.AT_LEFT && elevator.isComplete() && arm.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete() && arm.isComplete())){
            if((driveState == DriveStates.AT_LEFT && elevator.isComplete() && arm.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete() && arm.isComplete())){    
                intake.doEject();
                teleopCoralState = teleopCoralState.RAISE_ARM;
                Common.debug("Auto: state = RAISE_ARM");
            }
            break;

            case RAISE_ARM:
                if(intake.isComplete()){
                    arm.armUp();
                    if(algaeClear){
                        teleopCoralState = TelopCoralStates.MOVE_ELEVATOR_TO_ALGAE;
                        Common.debug("Auto: state = MOVE_ELEVATOR_TO_ALGAE");
                    } else {
                        teleopCoralState = TelopCoralStates.LOWER_ELEVATOR_TO_LOAD;
                        Common.debug("Auto: state = LOWER_ELEVATOR_TO_LOAD");
                    }
                }
            break;

            case MOVE_ELEVATOR_TO_ALGAE:
                if(arm.isComplete()){
                    if(algaeTarget == 2){
                        elevator.moveToHeight(elevator.ALGAE_TWO);
                        intake.spinAlgaeMotor();
                    }
                    if(algaeTarget == 3){
                        intake.spinAlgaeMotor();
                        elevator.moveToHeight(elevator.ALGAE_THREE);
                    }
                    if(elevator.armCanLower()){
                        arm.armDown();
                        teleopCoralState = TelopCoralStates.MOVE_ELEVATOR_PAST_ALGAE;
                        Common.debug("Auto: state = MOVE_ELEVATOR_PAST_ALGAE");
                    }
                }
            break;

            case MOVE_ELEVATOR_PAST_ALGAE:
                if(elevator.isComplete()){
                    elevator.moveToHeight(28);
                    teleopCoralState = TelopCoralStates.BACK_UP;
                    Common.debug("Auto: state = BACK_UP");
                }
            break;

            case BACK_UP:
                if(elevator.isComplete() && arm.isComplete()){
                    intake.stopAlgaeMotor();
                    arm.armUp();
                    driveX(-10);    //Robot relative drive
                    teleopCoralState = TelopCoralStates.LOWER_ELEVATOR_TO_LOAD;
                    Common.debug("Auto: state = LOWER_ELEVATOR_TO_LOAD");
                }
            break;

            case LOWER_ELEVATOR_TO_LOAD:
            if(algaeClear){
                if(driveState == DriveStates.STOPPED){
                    arm.armUp();
                    intake.kickAlgaeOut();
                    elevator.moveToHeight(elevator.CORAL_LOAD);
                    driveState = DriveStates.STOPPED;
                    teleopCoralState = TelopCoralStates.COMPLETE;
                    Common.debug("Auto: state = COMPLETE");     
                }
            } else {
                if(arm.isComplete()){
                    intake.kickAlgaeOut();
                    elevator.moveToHeight(elevator.CORAL_LOAD);
                    driveState = DriveStates.STOPPED;
                    teleopCoralState = TelopCoralStates.COMPLETE;
                    Common.debug("Auto: state = COMPLETE");
                }
            }
            break;

            /*case RAISE_ARM:
                if(elevator.isComplete()){
                    arm.armUp();
                    teleopCoralState = TelopCoralStates.COMPLETE;
                    Common.debug("Auto: state = COMPLETE");
                }
            break;*/

            case COMPLETE:
            intake.stopAlgaeMotor();
            break;

        }
    } 

    public void placeOneCoral(){
        switch(placeOneCoralState){
            case DRIVE_TO_REEF: //Start auto and drive to reef
            if(robotPos == RobotPos.MID){
                driveThrough(-30, -5, 180, 0, DriveStates.REEF_DRIVE); //was-26.5
            } else if(robotPos == RobotPos.LEFT){
                driveThrough(-50.821, 0, 135, 0, DriveStates.REEF_DRIVE);
            } else {
                driveThrough(-50.821, 0, 225, 0, DriveStates.REEF_DRIVE);  //Y was 26.15, heading 152.772
            }
            placeOneCoralState = PlaceOneCoralStates.LINE_UP;
            Common.debug("AUTO: State = LINE_UP");
            break;

            case LINE_UP:   //As robot lines up to coral, begin elevator and arm movements
            if(driveState == DriveStates.SLIDE_LEFT || driveState == DriveStates.SLIDE_RIGHT){
                elevator.moveToHeight(elevatorLevelTarget);
                //arm.movePosition(arm.MAX_ANGLE);
            placeOneCoralState = PlaceOneCoralStates.LOWER_ARM;
            Common.debug("Auto: state = LOWER_ARM");
            }
            break;

            case LOWER_ARM:
                double inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(elevator.armCanLower() && inchesRemaining < SAFE_SLIDE_INCHES){
                    arm.armDown();
                    placeOneCoralState = PlaceOneCoralStates.PLACE;
                    Common.debug("Auto: state = PLACE");
                }
            break;

            case PLACE: //Place coral when everything is at the right position
            //if((driveState == DriveStates.AT_LEFT && elevator.isComplete() && arm.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete() && arm.isComplete())){
            if((driveState == DriveStates.AT_LEFT && elevator.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete())){    
                intake.doEject();
                placeOneCoralState = PlaceOneCoralStates.RAISE_ARM;
                Common.debug("Auto: state = RAISE_ARM");
            }
            break;

            case RAISE_ARM:
                if(intake.isComplete()){
                    arm.armUp();
                    if(algaeClear){
                        placeOneCoralState = PlaceOneCoralStates.MOVE_ELEVATOR_TO_ALGAE;
                        Common.debug("Auto: state = MOVE_ELEVATOR_TO_ALGAE");
                    } else {
                        placeOneCoralState = PlaceOneCoralStates.LOWER_ELEVATOR_TO_LOAD;
                        Common.debug("Auto: state = LOWER_ELEVATOR_TO_LOAD");
                    }
                }
            break;


            case MOVE_ELEVATOR_TO_ALGAE:
                if(arm.isComplete()){
                    if(algaeTarget == 2){
                        elevator.moveToHeight(elevator.ALGAE_TWO);
                        intake.spinAlgaeMotor();
                    }
                    if(algaeTarget == 3){
                        intake.spinAlgaeMotor();
                        elevator.moveToHeight(elevator.ALGAE_THREE);
                    }
                    if(elevator.armCanLower()){
                        arm.armDown();
                        placeOneCoralState = PlaceOneCoralStates.MOVE_ELEVATOR_PAST_ALGAE;
                        Common.debug("Auto: state = MOVE_ELEVATOR_PAST_ALGAE");
                    }
                }
            break;

            case MOVE_ELEVATOR_PAST_ALGAE:
                if(elevator.isComplete()){
                    elevator.moveToHeight(28);
                    placeOneCoralState = PlaceOneCoralStates.BACK_UP;
                    Common.debug("Auto: state = BACK_UP");
                }
            break;

            case BACK_UP:
                if(elevator.isComplete() && arm.isComplete()){
                    intake.stopAlgaeMotor();
                    arm.armUp();
                    //driveThrough(10, 0, (swerve.getNavYaw() + 180), 20, DriveStates.STOPPED);
                    driveX(-10);
                    placeOneCoralState = PlaceOneCoralStates.LOWER_ELEVATOR_TO_LOAD;
                    Common.debug("Auto: state = LOWER_ELEVATOR_TO_LOAD");
                }
            break;

            case LOWER_ELEVATOR_TO_LOAD:
            if(algaeClear){
                if(driveState == DriveStates.STOPPED){
                    arm.armUp();
                    intake.kickAlgaeOut();
                    elevator.moveToHeight(elevator.CORAL_LOAD);
                    driveState = DriveStates.STOPPED;
                    placeOneCoralState = PlaceOneCoralStates.COMPLETE;
                    Common.debug("Auto: state = COMPLETE");     
                }
            } else {
                if(arm.isComplete()){
                    intake.kickAlgaeOut();
                    elevator.moveToHeight(elevator.CORAL_LOAD);
                    driveState = DriveStates.STOPPED;
                    placeOneCoralState = PlaceOneCoralStates.COMPLETE;
                    Common.debug("Auto: state = COMPLETE");
                }
            }
            break;

            case DRIVE_TO_STATION:
            if(intake.isComplete()){
                if(coralLeft){
                    if(robotPos == RobotPos.LEFT){
                        driveThrough(-147.894, 96.483, 33.1196, 40, DriveStates.STOPPED);
                    }
                    if(robotPos == RobotPos.RIGHT){
                        driveThrough(-134.462, 88.728, 326.5801, 35, DriveStates.STOPPED);
                    }
                    if(robotPos == RobotPos.MID){
                        if(midStation == true){
                            if(Common.time() >= startTime + 500){
                            }
                        } else{
                            placeOneCoralState = PlaceOneCoralStates.COMPLETE;
                            Common.debug("Auto: state = COMPLETE");
                        }
                    }
                } else{
                    if(robotPos == RobotPos.LEFT){
                        driveThrough(-134.462, -88.728, 33.4199, 35, DriveStates.STOPPED);
                    }
                    if(robotPos == RobotPos.RIGHT){
                        driveThrough(-147.894, -96.483, 146.8804, 40, DriveStates.STOPPED);
                    }
                    if(robotPos == RobotPos.MID){

                    }
                }
                placeOneCoralState = PlaceOneCoralStates.PICK_UP;
                Common.debug("Auto: state = PICK_UP");
            }
            break;

            case PICK_UP:
                if(driveState == DriveStates.STOPPED){
                    intake.startLoading();
                    placeOneCoralState = PlaceOneCoralStates.COMPLETE;
                    Common.debug("Auto: state = COMPLETE");
                }
                break;

            //All states before this will be the same for every auto

            case COMPLETE:
            intake.stopAlgaeMotor();
            break;

        }
    } 

    public void placeThreeCoral(){
        switch(placeThreeCoralState){
            case DRIVE_TO_REEF_ONE: //Start auto and drive to reef
            if(robotPos == RobotPos.MID){
                driveThrough(-30, -5, 180, 0, DriveStates.REEF_DRIVE); //was-26.5
            } else if(robotPos == RobotPos.LEFT){
                driveThrough(-130, -35, 60, 0, DriveStates.REEF_DRIVE);   // driveThrough(-150, -35, 60, 0, DriveStates.REEF_DRIVE);   //Was -50.821, -15 y
            } else {
                driveThrough(-130, 25, -60, 0, DriveStates.REEF_DRIVE);  //Y was 26.15, heading 152.772
            }
            placeThreeCoralState = PlaceThreeCoralStates.LINE_UP_ONE;
            Common.debug("AUTO: State = LINE_UP_ONE");
            break;

            case LINE_UP_ONE:   //As robot lines up to coral, begin elevator and arm movements
            if(driveState == DriveStates.SLIDE_LEFT || driveState == DriveStates.SLIDE_RIGHT){
                elevator.moveToHeight(elevatorLevelTarget);
                //arm.movePosition(arm.MAX_ANGLE);
            placeThreeCoralState = PlaceThreeCoralStates.LOWER_ARM_ONE;
            Common.debug("Auto: state = LOWER_ARM_ONE");
            }
            break;

            case LOWER_ARM_ONE:
                double inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(elevator.armCanLower() && inchesRemaining < SAFE_SLIDE_INCHES){
                    arm.armDown();
                    placeThreeCoralState = PlaceThreeCoralStates.PLACE_ONE;
                    Common.debug("Auto: state = PLACE_ONE");
                }
            break;

            case PLACE_ONE: //Place coral when everything is at the right position
            //if((driveState == DriveStates.AT_LEFT && elevator.isComplete() && arm.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete() && arm.isComplete())){
            if((driveState == DriveStates.AT_LEFT && elevator.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete())){    
                intake.doEject();
                placeThreeCoralState = PlaceThreeCoralStates.RAISE_ARM_ONE;
                Common.debug("Auto: state = RAISE_ARM_ONE");
            }
            break;

            case RAISE_ARM_ONE:
                if(intake.isComplete()){
                    //driveX(-5); //Z change
                    arm.armUp();
                    placeThreeCoralState = PlaceThreeCoralStates.LOWER_ELEVATOR_TO_LOAD_ONE;
                    Common.debug("Auto: state = LOWER_ELEVATOR_TO_LOAD");
                }
            break;

            case LOWER_ELEVATOR_TO_LOAD_ONE:
                if(arm.isComplete()){
                    intake.kickAlgaeOut();
                    elevator.moveToHeight(elevator.CORAL_LOAD);
                    driveState = DriveStates.STOPPED;
                    placeThreeCoralState = PlaceThreeCoralStates.DRIVE_TO_STATION_ONE;
                    Common.debug("Auto: state = DRIVE_TO_STATION_ONE");
                }
            break;
            //All states before this will be the same for every auto

            case DRIVE_TO_STATION_ONE:
                if(elevator.canDrive()){
                    if(robotPos == RobotPos.LEFT){
                        driveThrough(-15,5,45,5,DriveStates.STATION_DRIVE);    //driveThrough(-50,30,45,5,DriveStates.STATION_DRIVE); 
                        placeThreeCoralState = PlaceThreeCoralStates.DRIVE_TO_REEF_TWO;
                        Common.debug("Auto: state = DRIVE_TO_REEF_TWO");
                    } else {
                        driveThrough(-20, -15, -45, 5, DriveStates.STATION_DRIVE);
                        placeThreeCoralState = PlaceThreeCoralStates.DRIVE_TO_REEF_TWO;
                        Common.debug("Auto: state = DRIVE_TO_REEF_TWO");
                    }
                }
            break;

            /* case PICK_UP_ONE:
                if(driveState == DriveStates.STOPPED){
                    placeThreeCoralState = PlaceThreeCoralStates.DRIVE_TO_REEF_TWO;
                    Common.debug("Auto: state = DRIVE_TO_REEF_TWO");
                }
                break; */

            case DRIVE_TO_REEF_TWO:
                if(intake.isLoaded()){
                    if(robotPos == RobotPos.LEFT){
                        coralLeft = !coralLeft;   //coralLeft = !coralLeft; <- real code
                        driveThrough(metersToInches(2.1), metersToInches(-1), 65, 5, driveState.REEF_DRIVE);    //Was 60 degrees
                        placeThreeCoralState = PlaceThreeCoralStates.LINE_UP_TWO;
                        Common.debug("Auto: state = LINE_UP_TWO");
                    }
                    if(robotPos == RobotPos.RIGHT){
                        coralLeft = !coralLeft;
                        driveThrough(metersToInches(2.1), metersToInches(1), -65, 5, driveState.REEF_DRIVE);
                        placeThreeCoralState = PlaceThreeCoralStates.LINE_UP_TWO;
                        Common.debug("Auto: state = LINE_UP_TWO");
                    }
                }
            break;

            case LINE_UP_TWO: //As robot lines up to coral, begin elevator and arm movements
            if(driveState == DriveStates.SLIDE_LEFT || driveState == DriveStates.SLIDE_RIGHT){
                elevator.moveToHeight(elevatorLevelTarget);
                //arm.movePosition(arm.MAX_ANGLE);
            placeThreeCoralState = PlaceThreeCoralStates.LOWER_ARM_TWO;
            Common.debug("Auto: state = LOWER_ARM_TWO");
            }
            break;

            case LOWER_ARM_TWO:
                inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(elevator.armCanLower() && inchesRemaining < SAFE_SLIDE_INCHES){
                    arm.armDown();
                    placeThreeCoralState = PlaceThreeCoralStates.PLACE_TWO;
                    Common.debug("Auto: state = PLACE_TWO");
                }
            break;

            case PLACE_TWO: //Place coral when everything is at the right position
            //if((driveState == DriveStates.AT_LEFT && elevator.isComplete() && arm.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete() && arm.isComplete())){
            if((driveState == DriveStates.AT_LEFT && elevator.isComplete()) || (driveState == DriveStates.AT_RIGHT && elevator.isComplete())){    
                intake.doEject();
                placeThreeCoralState = PlaceThreeCoralStates.RAISE_ARM_TWO;
                Common.debug("Auto: state = RAISE_ARM_TWO");
            }
            break;

            case RAISE_ARM_TWO:
                if(intake.isComplete()){
                    arm.armUp();
                    placeThreeCoralState = PlaceThreeCoralStates.LOWER_ELEVATOR_TO_LOAD_TWO;
                    Common.debug("Auto: state = LOWER_ELEVATOR_TO_LOAD");
                }
            break;

            case LOWER_ELEVATOR_TO_LOAD_TWO:
                if(arm.isComplete()){
                    elevator.moveToHeight(elevator.CORAL_LOAD);
                    driveState = DriveStates.STOPPED;
                    placeThreeCoralState = PlaceThreeCoralStates.COMPLETE;
                    Common.debug("Auto: state = DRIVE_TO_STATION_TWO");
                }
            break;

            case COMPLETE:
            break;

        }
    } 


    public void update() {
        vision.update();
        coralVision.update();

        // Accomodate DriveStates
        switch(driveState) {
            case STOPPED:
                if(DriverStation.isAutonomous()){
                    swerve.drive(0,0,0);
                }
                break;
            case DRIVE_THROUGH:
                // Determine how far robot has traveled -- current pose less starting pose
                Pose2d currPose = swerve.pose;
                //System.out.print(startingPose);
                inchesTraveled = metersToInches(distance(startingPose.getX(), startingPose.getY(), currPose.getX(), currPose.getY()));
                //inchesTraveled = distance(startingPose.getX(),startingPose.getY(),currPose.getX(),currPose.getY());
                double inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                Common.dashNum("Auto: InchesRemaining", inchesRemaining);
                // If driven to the target distance, then transition to the vision track.
                if (inchesRemaining <= 0) {
                    driveState = nextState;
                } else {
                // Keep driving. Calculate rotational velocity needed, so that it completes before we end the drive.
                    if (inchesTraveled > rotateDelayInches) {
                        targetVelR = calcRotationalVel(inchesRemaining, targetHeading);
                    } else {

                        targetVelR = 0.0;
                    }
                    // Drive the bot
                    swerve.driveFieldOrientedVelocity(targetVelX, targetVelY, targetVelR);
                    //swerve.driveVelocity(targetVelX, targetVelY, targetVelR);
                }
                break;

            case DRIVE_X:
                currPose = swerve.pose;
                inchesTraveled = Math.abs(metersToInches(distance(startingPose.getX(), startingPose.getY(), currPose.getX(), currPose.getY())));
                inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(inchesRemaining <= 0){       
                    swerve.drive(0,0,0);
                    if(DriverStation.isAutonomous()){
                        if(placeThreeCoralState == PlaceThreeCoralStates.LOWER_ARM_ONE || placeThreeCoralState == PlaceThreeCoralStates.LOWER_ELEVATOR_TO_LOAD_ONE){    //Z change
                            driveState = DriveStates.STOPPED;
                        } else {
                            driveState = DriveStates.STATION_DRIVE;
                        }
                    } else {
                        driveState = DriveStates.STOPPED;
                    }
                } else {
                    swerve.driveVelocity(targetVelX, 0, 0);
                }
            break;

            //Will be used to drive towards station in auto
            case DRIVE_Y:
                currPose = swerve.pose;
                inchesTraveled = Math.abs(metersToInches(distance(startingPose.getX(), startingPose.getY(), currPose.getX(), currPose.getY())));
                inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(inchesRemaining <= 0){
                    swerve.drive(0, 0, 0);
                    driveState = DriveStates.STATION_DRIVE;
                } else {
                    if (inchesTraveled > rotateDelayInches) {
                        targetVelR = calcRotationalVel(inchesRemaining, targetHeading);
                    } else {
                        targetVelR = 0.0;
                    }
                    swerve.driveVelocity(0, targetVelY, targetVelR);
                }
            break;

            case REEF_DRIVE:
                double [] vels = vision.driveToTargetVelocities();
                algaeTarget = getAlgaeHeight();
                swerve.driveVelocity(vels[0], vels[1], vels[2]);
                if(vision.targetDistance() <= 36){  //Z change
                    elevator.moveToHeight(12);
                }
                if(vision.atReefTarget()) {  //We've reached the target, now slide left or right
                    if (coralLeft) {
                        slideLeftRight((SLIDE_INCHES - vision.leftRightInches()) - 1.75);
                        //driveState = DriveStates.SLIDE_RIGHT;
                    } else {
                        slideLeftRight(-(SLIDE_INCHES + vision.leftRightInches()));
                        //driveState = DriveStates.SLIDE_LEFT;
                    }
                }
            break;
            case STATION_DRIVE:
                intake.stopAlgaeMotor();
                vels = coralVision.driveToTargetVelocities();
                swerve.driveVelocity(vels[0], vels[1], vels[2]);
                if(coralVision.atStationTarget()) {  //We've reached the target
                    driveX(0);  //To drive after vision has lost sight of target
                }
            break;
            case SLIDE_LEFT:
                currPose = swerve.pose;
                inchesTraveled = metersToInches(distance(startingPose.getX(), startingPose.getY(), currPose.getX(), currPose.getY()));
                inchesRemaining = targetDist - inchesTraveled;
                if(inchesRemaining <= 0){   //If at target distance, stop          
                    swerve.drive(0,0,0);
                    driveState = DriveStates.AT_LEFT;
                } else {
                    swerve.driveVelocity(0, SLIDE_VELOCTIY, 0);
                }
                break;
            case SLIDE_RIGHT:
                currPose = swerve.pose;
                inchesTraveled = Math.abs(metersToInches(distance(startingPose.getX(), startingPose.getY(), currPose.getX(), currPose.getY())));
                inchesRemaining = Math.abs(targetDist) - inchesTraveled;
                if(inchesRemaining <= 0){   //If at coral branch, stop          
                    swerve.drive(0,0,0);
                    driveState = DriveStates.AT_RIGHT;
                } else {
                    swerve.driveVelocity(0, -SLIDE_VELOCTIY, 0);
                }
            break;
            case AT_LEFT:
                swerve.driveVelocity(0, 0, 0);
            break;
            case AT_RIGHT:
                swerve.driveVelocity(0, 0, 0);
            break;
        }

        if(DriverStation.isAutonomous()){
             // AUTO steps
            switch(autoMode){
                case PLACE_ONE_CORAL:
                   placeOneCoral();
                break;

                case PLACE_THREE_CORAL:
                    placeThreeCoral();
                break;
            }
            Common.debug("AUTO CORAL");
        } else {
            //TELEOP steps
            teleopCoral();
            Common.debug("TELEOP_CORAL");
        }

        debug();
    }  // update()
   
   
    public void debug(){
        Common.dashNum("auto: inches traveled", inchesTraveled);
        Common.dashNum("auto: targetVelocityX", targetVelX);
        Common.dashNum("auto: targetVelocityY", targetVelY);
        Common.dashNum("auto: targetVelocityR", targetVelR);
        Common.dashNum("auto: targetHeading", targetHeading);
        Common.dashStr("auto: drivestate", driveState.toString());
        if (coralLeft == true){
            Common.dashStr("auto: coral side", "LEFT");
        } else {
            Common.dashStr("auto: coral side", "RIGHT");
        }
        Common.dashBool("auto: clear algae", algaeClear);
        Common.dashNum("auto: Coral level target", getCoralLevelTarget());
        Common.dashStr("auto: robot position", robotPos.toString());
        Common.dashStr("auto: autoMode", autoMode.toString());
    }
}
