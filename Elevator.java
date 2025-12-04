package frc.robot;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

//import edu.wpi.first.wpilibj.CounterBase.EncodingType;
import edu.wpi.first.wpilibj.DigitalInput;
//import edu.wpi.first.wpilibj.Encoder;

//import edu.wpi.first.wpilibj.CounterBase.EncodingType;
//import edu.wpi.first.wpilibj.Encoder;

public class Elevator {



	TalonFX elevatorop = new TalonFX(40);
	//private Encoder encoder;
	private DigitalInput lowerLimit = new DigitalInput(Constants.DIO_LOWER_LIMIT);
	public double encoder_offset = 0.0;
	//public Arm arm;

	public final double COUNTS_PER_INCH = 56.197754/37.5,	 // was 19.3/13,	//Encoder counts divided by inches traveled.
		//Absolute elevator travel range in inches, from limit switch to fullest extension.
		ELEVATOR_HEIGHT = 52,//51.85,	//was 51
		// The distance from absolute height that the elevator is considered safe to.
		SAFETY_MARGIN = 0.15,	//Was .2
		// The maximum height that the robot is allowed
		SAFE_HEIGHT = ELEVATOR_HEIGHT - SAFETY_MARGIN,
		//How close to the targetHeight that elevator can be to complete
		ACCEPTABLE_ERROR = 0.25, //Was .5
		//The location of the magnetic switch in inches, just below trigger point
		MAG_SWITCH_POINT = 23.65, //was 23.75 
		//The maximum power that the elevator can be run at upward
		MAX_UP_POWER = 1.0,//.8, // was .3
		MAX_DOWN_POWER = -.6, // was -.3
		//The minimum power that the elevator can be run
		MIN_UP_POWER = 0.11,
		MIN_DOWN_POWER = -0.08,
		HOMING_POWER = -0.10,	//Power sent to motor to to return to homing position
		//GRAVITY_HOLD_POWER = 0.1, // Not being used in the code.
		//The maximum power change; for power curving of PID and Xbox
		MAX_DELTA_POWER = 0.1, 
		//In inches per second, for velocity ramping
		MIN_VELOCITY = 4,	//Was 2
		//In inches per second, for position PID
		MAX_POS_VELOCITY = 95,//80,//60,//48, // Was: 120in/s
		//Maximum velocity while using the joystick
		MAX_J_VELOCITY = 15,//10,//6, // Was: 10 in/s
		//For encoder test function, test is only performed if power is above the minimum. 
		ENCODER_MIN_UP = 0.2, ENCODER_MIN_DOWN = -0.15,
		//The distance from the floor that the arm pivots in inches
		INCHES_FROM_FLOOR = 10.5,
		//How much safe space (in inches) to remove taking into account the bumpers
		BUMPER_OFFSET = 7.5,
		//How much space (in inches) to be used as a buffer in order to prevent collisions
		ARM_ARC_BUFFER = 2,
		//How far, in inches, the bottom of the forbar is from its respective pivot point.
		FORBAR_YEXT = 2,
		//For Velocity ramping
		DANGER_VEL_ZONE = 5,	//Was 10
		//The distance from the floor to the arm pivot on the elevator in inches.
		ARM_PIVOT_TO_FLOOR = 10.5,
		//How much safe space (in inches) to remove taking into account the bumpers
		BUMPER_INCHES_TO_FLOOR = 7.5,
		//Minimum Y distance above bumper or floor to hand 
		Y_HAND_SAFETY = .5,
		//Minimum Y distance above floor.
        Y_HAND_FLOOR_SAFETY = 1.0,  //was 1.5
		//How far, in inches, the bottom of the hand from the pivot of the fourbar.
		Y_HAND_EXT = 10.87,
		//The minimum angle at which the bumper can be cleared.
		MIN_BUMPER_CLEAR_ANGLE = -10, //was -5, -4.5
		MIN_BUMPER_CLEAR_HEIGHT = 4,
		//The length of the arm in inches pivot to pivot.
		ARM_LEN = 19.887,
		PIVOT_TO_BOTTOM = 5.875,
		DISTANCE_TO_LOWER_ARM = 3,	//Was 6, //Inches away from target to lower arm
		DISTANCE_TO_DRIVE = 10.0, //Inches above home where robot can start driving
		//These are the heights the elevator needs to be at to place coral at different levels
		CORAL_ONE = 4,
		CORAL_TWO = 11.81, //was 16.8
		CORAL_THREE = 26.67, //Was 30.99
		CORAL_FOUR = SAFE_HEIGHT,//51.7,	//was 51.3
		CORAL_LOAD = 0.0,
		ALGAE_TWO = 17.0,	//was 15.96,	//Heights to remove algae
		ALGAE_THREE = 34.8;

		//Reduced speed zone at upper and lower limits in inches.
	final int DANGER_ZONE = 10;

	//Height constants
	public final double LOW_STOW = 27,
	HIGH_STOW = 0;

	double velocity = 0.0,
			// Target Height which is feed to Position PID via pidDisMove()
			targetHeight = 0.0,
			//The last power that was set
			lastPower = 0.0,
			//-1 is not moving, 0 or greater is moving
			moveCheck = -1,
			//The previous counts of the encoder 
			previousCounts = 0.0;
	long startTime;
	
	PositionByVelocityPID pid = new PositionByVelocityPID(0, SAFE_HEIGHT, -MAX_POS_VELOCITY, MAX_POS_VELOCITY, MAX_DOWN_POWER, MAX_UP_POWER, 0, "Elevator PID");
	double velP = 0.003, velI = 0.0, velD = 0.0;	//P was .005
	double posP = 7, posI = 0.0, posD = 0.0;	//P was 5

	public enum States {
		STOPPED, //The state that elevator starts, does nothing unless the home function is run.
		HOMING,  //Brings elevator slowly to the bottom most position possible, sets the offset. Must be done before any use of elevator.
		HOLDING, //State of the elevator holding position, both types of elevator usage can be used from this state.
		MOVING, //State of elevator moving to a target position within the ACCEPTABLE_ERROR.
		JOYSTICK; //Moves the elevator by a desired power returns to IDLE after setting the power once.
		//START; //Executes at the beginning of auto.
	}
	States state = States.STOPPED;

public Elevator() {
		//encoder = new Encoder(Constants.DIO_LIFT_ENCODER_A, Constants.DIO_LIFT_ENCODER_B, true, EncodingType.k4X);
		//elevatorLeft.setInverted(true);
		var currentConfigs = new MotorOutputConfigs();
		currentConfigs.Inverted = InvertedValue.Clockwise_Positive;
		//currentConfigs.NeutralMode = NeutralModeValue.Brake;
		elevatorop.getConfigurator().apply(currentConfigs);

		pid.setVelocityScalars(velP, velI, velD);
		pid.setVelocityInverted(true);
		pid.setPositionScalars(posP, posI, posD);
		pid.setPositionInverted(true);
		//arm = new Arm(this);
		
		//Thread t = new Thread(new MagSwitchTask()); // This starts the new thread for the magnetic sensor.
		//t.start();
	}

	/**
	 *  Initialize elevator variables whenever enabling robot
	 * 
	 * @param power
	 */
	public void init() {
		targetHeight = 0;
		elevatorop.setNeutralMode(NeutralModeValue.Brake);
		setPower(0.0);
		lastPower = 0;
		//resetEncoder();
		//arm.init();
		home();
	}

	/**
	 * A safe function to set the power of the elevator, cannot exceed MAX_POWER
	 * 
	 * @param power - power to run the elevator at, + = up and - = down
	 */
	public void setPower(double power) {
		//Common.dashNum("setPower passed power", power);
		if (power > 0.0) {  //Move up
			if(getInches() >= SAFE_HEIGHT) { //hard limit on expected height
				power = 0.0;
			/*} //NOTE: encoderTest is doing this safety check. Not needed here.
				else if(!magSwitchSafe()) {  //Have we made it to the magnetic switch trigger point(limit switch false = reached)
				power = 0.0;
				Common.debug("Magnetic switch fail, HOMING");
				state = States.HOMING; */
			} else if(getInches()>= SAFE_HEIGHT-DANGER_ZONE) {
				power = Math.min(power, Common.map(SAFE_HEIGHT-getInches(), 0.0, DANGER_ZONE, MIN_UP_POWER, MAX_UP_POWER));
			} else {
				power = Math.min(power, MAX_UP_POWER);
			}
		} else {  //Moving Down
			//double safeHeight = minArmSafeHeight(arm.getPosition());
			//double safeHeight = SAFE_HEIGHT;
			if (atBottom()) 
				power = 0.0;
			/*if (getInches() < safeHeight && state != States.HOMING) { 
				power = 0.0;
			} else {
				if(state != States.HOMING) {
					if (getInches() - safeHeight <= DANGER_ZONE) { // This is for the lower danger zone.
						power = Math.max(power, Common.map(getInches() - safeHeight, 0.0, DANGER_ZONE, MIN_DOWN_POWER, MAX_DOWN_POWER));
					} else {
						power = Math.max(power, MAX_DOWN_POWER);
					}
				}
			} */
		}
		power = encoderTest(power); 

		lastPower = power;
		//elevatorRight.set(power); 
		elevatorop.set(power);
		//elevatorLeft.set(power);
		Common.dashNum("Elevator: power", power);
	}

/**
	 * Limits elevator acceleration for safety
	 * 
	 * @param targetPower -The goal power of the function
	 */
	public void accelPower(double targetPower) {
		double power = 0; 	
		if (Math.abs(lastPower - targetPower) > MAX_DELTA_POWER) {
			if (lastPower > targetPower) {
				power = lastPower - MAX_DELTA_POWER;
			} else {
				power = lastPower + MAX_DELTA_POWER;
			}
		} else {
			power = targetPower;
		}
		setPower(power);
	}
	
	/** 
	 * Test that encoder is registering movement.  Set Power to zero and re-home if not.
	 *
	 * @param power - Current power to be tested.
	 */
	public double encoderTest(double power) {
		if (moveCheck == -1) {  //If not currently testing
			if (power > ENCODER_MIN_UP || power < ENCODER_MIN_DOWN) {  //Is power great enough to move elevator?
				moveCheck = 1;  //Start check counter 
			}
		} else {
			if (power < ENCODER_MIN_UP && power > ENCODER_MIN_DOWN) {  //Is power not great enough to move elevator?
				moveCheck = -1; //Stop checking
			}
			if (moveCheck >= 3) {  //Test encoder movement after 3 cylces
				if (state != States.HOMING) {
					if (getVelocity() == 0) {

						Common.debug("ENCODER FAULT: Velocity is still zero, State = HOMING"+"power:"+power);
						state = States.HOMING;
						power = 0.0;
					} 
					if (getEncoder() == previousCounts) {
						Common.debug("ENCODER FAULT: Count is the same as previous, state = HOMING"+getEncoder()+"power"+power);
						state = States.HOMING;
						power = 0.0;
					}
				}
				moveCheck = 1;  //Restart counter
				previousCounts = getEncoder();
			} else {
				moveCheck += 1;
			}
		}
		return power;
	}
	
	/**
	 * Uses a pid to move the robot at a target velocity
	 * 
	 * @param targetVelocity -The target speed for the robot to move in inches per second
	 */
	public void pidVelMove(double targetVelocity) {
		 
		if (targetVelocity >= 0.0) {
			if (getInches() >= SAFE_HEIGHT - DANGER_VEL_ZONE) {
				double rampMap = Common.map(SAFE_HEIGHT-getInches(), 0, DANGER_VEL_ZONE, MIN_VELOCITY, MAX_J_VELOCITY);
				targetVelocity = Math.min(targetVelocity, rampMap);
			}
		} else {
			if (getInches() >= DANGER_VEL_ZONE) {
				double rampMap = Common.map(getInches(), 0, DANGER_VEL_ZONE, -MIN_VELOCITY, -MAX_J_VELOCITY);
				targetVelocity = Math.max(targetVelocity, rampMap);
			}
		}
		pid.setTargetVelocity(targetVelocity);
		double pidVelCalc = pid.calcVelocity(getVelocity());
		Common.dashNum("pidVelCalc", pidVelCalc);
		accelPower(pidVelCalc);
	}

/**
	 * Uses a PID to move the robot to a targetHeight or minimum safe height for arm.
	 */
	public void pidDisMove() {
		//double safeTarget = Math.max(targetHeight, minArmSafeHeight(arm.getPosition()));
		double safeTarget = targetHeight;
		pid.setTargetPosition(safeTarget);
		double pidDisCalc = pid.calc(getInches(), getVelocity());
		Common.dashNum("pidDisCalc", pidDisCalc);
		accelPower(pidDisCalc);
	}

	/**
	 * Gets if the elevator is pressing limit switch at bottom
	 * 
	 * @return - true = elevator is at bottom
	 */
	public boolean atBottom() {
		if (lowerLimit.get()) {
			return false;
		} else {
			return true;
		}
	}

/**
	 * Starts homing the elevator and ensure Arm moves up to accomodate
	 */
	public void home() {
		//
		Common.debug("Elevator: Homing");
		state = States.HOMING;
		//double safeAngle = Math.max(arm.MIN_HOMING_ANGLE, arm.getPosition());
		//arm.movePosition(safeAngle);
	}



/**
	 * Gets the state of the elevator.
	 * 
	 * @return -The current state of the elevator.
	 */
	public States getState() {
		return state;
	}

/**
	 * Returns passed state in a human-readable way.
	 * @param enumerableState The current state as an enumerable.
	 * @return The current state as a string.
	 */
	public String getStateReadable(States enumerableState){
		return enumerableState.toString();
	}

	/**
	 * Resets the offset of the encoder
	 */	
	public void resetEncoder(){
		encoder_offset = -elevatorop.getPosition().getValueAsDouble();
		
	}

	/**
	 * Gets the raw encoder counts + the offset in counts 
	 * 
	 * @return -The current height of the elevator in counts
	 */
	public double getEncoder() {
		return elevatorop.getPosition().getValueAsDouble() + encoder_offset;
	}

    public double countsToInches(double encoderCount){
        return encoderCount/COUNTS_PER_INCH;
    }

    public double inchesToCounts(double inches){
        return COUNTS_PER_INCH*inches;
    }
	
	/**
	 * Gets the current height of the elevator in inches
	 * 
	 * @return - height in inches 
	 */
	public double getInches() {
		return countsToInches(getEncoder());
	}

		/**
	 * The velocity of the elevator.
	 * 
	 * @return - the velocity in inches per second.
	 */
	public double getVelocity() {
		return elevatorop.getVelocity().getValueAsDouble();
	}
	
	/**
	 * Function designed for joystick control of elevator.
	 * Only works for one cycle.
	 * 
	 * @param jInput -The velocity mapped for 1.0(max down) to -1.0(max up) to move the elevator at
	 */
	public void joystickControl(double jInput) {
		//overrules moveToHeight()
		//Common.dashNum("Elevator Joystick", jInput);
		//if (state != States.STOPPED && state != States.HOMING && Robot.isTeleopAllowed()){
		if (state != States.STOPPED){	//if (state != States.STOPPED && state != States.HOMING){
			if (jInput != 0) {
				double jMap = Common.map(-jInput, -1, 1, -MAX_J_VELOCITY, MAX_J_VELOCITY);
				//Common.dashNum("jMap", jMap);
				velocity = jMap;
				//Common.debug("New state Joystick");
				state = States.JOYSTICK;
			}
		}
	}

	/**
	 * Starts moving the elevator to a target height.  In turn it inititates
	 * and Arm move to a safe angle for that height.
	 * 
	 * @param targetHeight - Height in inches
	 */
	public void moveToHeight(double inches) {
		if (state != States.STOPPED && state != States.HOMING && state != States.JOYSTICK) {
			this.targetHeight = inches;  // pidDISMove() will use this target control position PID
			//double safeAngle = minArmSafeAngle(inches);
			//if (arm.getPosition() < safeAngle) {
				//swCommon.debug("Elevator forcing arm angle");
			//	arm.movePosition(safeAngle);
			//}
			//pid.setTargetPosition(inches);
			state = States.MOVING;
		}
	}

	/*public void moveToLevelFour(){	//Move up to the position needed to plave coral in highest level
		this.targetHeight = SAFE_HEIGHT;
		state = States.MOVING;
	} */

	/**
	 * Whether or not the elevator is within acceptable range of the position target.
	 * 
	 * @return - complete
	 */
	public boolean isComplete() {
		//	return Math.abs(pid.getTargetPosition() - getInches()) < ACCEPTABLE_ERROR;
			return Math.abs(targetHeight - getInches()) < ACCEPTABLE_ERROR;
		}

	public boolean armCanLower(){	//Arm can lower when close enough to target
		if(Math.abs(targetHeight - getInches()) <= DISTANCE_TO_LOWER_ARM){
			return true;
		} else {
			return false;
		}
	}

	public boolean canDrive(){
		if(Math.abs(targetHeight - getInches()) <= DISTANCE_TO_DRIVE){
			return true;
		} else {
			return false; 
		}
	} 

		/**
	 * Prints standard debug information about elevator components.
	 */
	public void debug() {
		Common.dashNum("Elevator: Target Height", this.targetHeight);
		//Common.dashNum("Elevator Encoder", getEncoder());
		Common.dashNum("Elevator: Encoder in Inches", getInches());
		//Common.dashBool("Magnetic Sensor Safe", magSwitchSafe());
		//Common.dashBool("at Mag Switch", atMagSwitch());
		Common.dashBool("Elevator: At Bottom", atBottom());
		Common.dashStr("Elevator: Current State", state.toString());
		Common.dashNum("Elevator: Current Velocity", getVelocity());
		Common.dashNum("Elevator: Position PID Target", pid.getTargetPosition());
		Common.dashNum("Elevator: Velocity PID Target", pid.getTargetVelocity());
		//Common.dashNum("Get Rate", encoder.getRate());
	}

	/**
	 * Update function that should be the last run of all elevator functions.
	 * Exports certain values to smart dashboard and runs the state process of the elevator
	 */
	public void update() {
		pid.update();
		switch(state) {
		case STOPPED:
			setPower(0.0);
			break;
		case HOMING:
			if (atBottom()) { 
				resetEncoder();
				targetHeight = 0.0;
				setPower(0.0);
				lastPower = 0;
				//pid.setTargetPosition(1);
				// state = States.HOLDING;
				// moveToHeight(1);
				Common.debug("New state Holding");
				state = States.HOLDING;
			} else {
				setPower(HOMING_POWER);  //was -0.10
			}
			break;
		/*case START:
			state = States.HOMING;
			//moveToHeight(5);
			break;*/
		case HOLDING:
			pidDisMove();
			break;
		case MOVING:
			if (isComplete()) {
				state = States.HOLDING;
			}
			pidDisMove();
			break;
		case JOYSTICK:
			pidVelMove(velocity);
			//accleMove(speed);
			//Common.debug("new State Idle");
			if (state == States.JOYSTICK){
				// Each cycle, JOYSTICK can set velocity, but we'll predict where elevator would coast to if joystick input stops.
				// The JOYSTICK state only lasts one cycle, but if joystick is held, it updates every cycle via joystickControl().
				state = States.MOVING;
				// Set an predicted height for elevator based on current velocity
				double predictedHeight = getInches() + 0.13*getVelocity();
				// Contstrain to safe target height, based on safety for arm angle and elevator safe max height.
				//targetHeight = (Math.max(minArmSafeHeight(arm.getPosition()), Math.min(SAFE_HEIGHT, predictedHeight)));
				targetHeight = Math.min(SAFE_HEIGHT,predictedHeight);
			}
			break;
		}
		debug();
		//arm.update();
	}

}



