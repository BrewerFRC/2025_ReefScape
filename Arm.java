package frc.robot;

//import com.revrobotics.spark.SparkMax;
//import edu.wpi.first.wpilibj.AnalogInput;
//import edu.wpi.first.wpilibj.DigitalInput;
//import edu.wpi.first.wpilibj.Talon;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import frc.robot.Arm.ArmStates;


public class Arm {

    //private Elevator elevator;

    private double UP = 0.15;   //was.15
    private double DOWN = -0.45;    //was -.35
    private double UP_HOLDING = 0.18; //was.16 //was .12
    private double DOWN_HOLDING = - 0.33;    //Was .23
    private double power;
    private double MIN_ELEVATOR_SAFE = 12;

    private long timer = 0;
    private int UP_TIME = 250;
    private int DOWN_TIME = 125;//500;
    

    private static final Spark armMotor = new Spark(Constants.ARM_Motor_Channel);

     /*public Arm(Elevator elevator) {
		this.elevator = elevator;
     }*/

    public enum ArmStates{
        MOVING_UP,    // The arm is moving up
        MOVING_DOWN,    // The arm is moving down
        ARM_UP,       // arm is up
        ARM_DOWN;     // arm is down
    }

    private ArmStates armState = ArmStates.MOVING_UP;

    public void init(){
        armMotor.setInverted(true);
        armUp();
    }

    /*public boolean elevatorSafe() {
		if (getPosition() > MIN_ELEVATOR_SAFE) {
			return true;
		}
		return false;
	} */

    public boolean isComplete(){
        return (armState == ArmStates.ARM_UP || armState == ArmStates.ARM_DOWN);
    }

    public void armUp(){
        timer = Common.time() + UP_TIME;
        armState = ArmStates.MOVING_UP;
    }
	public void armDown(){
        timer = Common.time() + DOWN_TIME;
        armState = ArmStates.MOVING_DOWN;
    }

    public void update(){
        switch (armState){
            case MOVING_UP:
                power = UP;
                if (Common.time() >= timer){
                    armState = ArmStates.ARM_UP;
                }
            break;

            case MOVING_DOWN:
                power = DOWN;
                if (Common.time() >= timer){
                    armState = ArmStates.ARM_DOWN;
                }
            break;

            case ARM_UP:
                armMotor.set(UP_HOLDING);
            break;

            case ARM_DOWN:
                armMotor.set(DOWN_HOLDING);
            break;
        }
        armMotor.set(power);
        debug();

    }

    public void debug(){
        Common.dashStr("Arm: State", armState.toString());
        Common.dashNum("Arm: power", power);
    }

}