package frc.robot;

//import com.ctre.phoenix6.configs.MotorOutputConfigs;
//import com.ctre.phoenix6.hardware.TalonFX;
//import com.ctre.phoenix6.signals.InvertedValue;
//import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.Spark;

public class AlgaeArm {
    //TalonFX algaearm = new TalonFX(24);
    private static final Spark algaearm = new Spark(Constants.ALGAEARM_Motor_Channel);
    private static final Spark algaeintakeeject = new Spark(Constants.ALGAEIntakeEject_Motor_Channel);

	private DigitalInput homelimit = new DigitalInput(Constants.ALGAE_HOME_LIMIT); // put in numbers perchance
	private DigitalInput outlimit = new DigitalInput(Constants.ALGAE_OUT_LIMIT);


    private double HOLDING_OUT = 0.0;//0.1
    private double HOLDING_HOME = -0.1;//-0.1    
    private double MOVING_OUT = 0.5; 
    private double MOVING_HOME = -0.5;
    private double INTAKE_POWER = -1.0;
    private double EJECT_POWER = 0.9;  // was 1.0
    private double power;
    private double Apower;

    //private long INTAKE_COUNTS = 100;
    //private long EJECT_COUNTS = 100;


    //private long timer = 0;
    //private double ejectCount = 0;
    //private double intakeCount = 0;



   /* public AlgaeArm(){
        //var currentConfigs = new MotorOutputConfigs();
		//currentConfigs.Inverted = InvertedValue.Clockwise_Positive;
		//algaearm.getConfigurator().apply(currentConfigs);
        
    }*/
    public void init(){
        //algaearm.setInverted(true);
        algaeintakeeject.setInverted(true);
    }

    private enum AlgaeArmStates{
        ALGAE_ARM_OUT,
        ALGAE_ARM_HOME,
        ALGAE_ARM_MOVING_OUT,
        ALGAE_ARM_MOVING_HOME,
    }

    private enum AlgaeIntakeStates{
        ALGAE_IDLE,
        ALGAE_HOLD,
        ALGAE_INTAKE,
        ALGAE_EJECT;
    }

    private AlgaeIntakeStates algaeIntakeState = AlgaeIntakeStates.ALGAE_IDLE;
    private AlgaeArmStates algaeArmState = AlgaeArmStates.ALGAE_ARM_HOME; 

    public boolean algaeArmOut(){   //Checks if the arm is out and touching the limit switch
        return !outlimit.get();

    }
	public boolean algaeArmHome(){   //Checks if the arm is at Home and touching the limit switch
        return !homelimit.get();
    }
    public void moveAlgaeArmOut(){
        algaeArmState = AlgaeArmStates.ALGAE_ARM_MOVING_OUT;
    }
    public void moveAlgaeArmHome(){
        algaeArmState = AlgaeArmStates.ALGAE_ARM_MOVING_HOME;
    }
    public void algaeArmIntake(){
        algaeIntakeState = AlgaeIntakeStates.ALGAE_INTAKE;
    }
    public void algaeArmEject(){
        algaeIntakeState = AlgaeIntakeStates.ALGAE_EJECT;
    }
    public void forceEjectAlgae(){
        algaeintakeeject.set(EJECT_POWER);
    }
    public void forceIntakeAlgae(){
        algaeintakeeject.set(INTAKE_POWER);
    }
    public void algaeStop(){
        if (algaeIntakeState == AlgaeIntakeStates.ALGAE_INTAKE || algaeIntakeState == AlgaeIntakeStates.ALGAE_HOLD){
            algaeIntakeState = AlgaeIntakeStates.ALGAE_HOLD;    
        } else {
            algaeIntakeState = AlgaeIntakeStates.ALGAE_IDLE;
        }
    }

    public void update(){
        switch (algaeArmState){
            case ALGAE_ARM_OUT:
                power = HOLDING_OUT;
            break;

            case ALGAE_ARM_HOME:
                power = HOLDING_HOME;
            break;

            case ALGAE_ARM_MOVING_OUT:
            if (algaeArmOut()){
                power = HOLDING_OUT;
                algaeArmState = AlgaeArmStates.ALGAE_ARM_OUT;
            } else {
                power = MOVING_OUT;
            }
            break;

            case ALGAE_ARM_MOVING_HOME:
            if (algaeArmHome()){
                power = HOLDING_HOME;
                algaeArmState = AlgaeArmStates.ALGAE_ARM_HOME;
            } else {
                power = MOVING_HOME;
            }
            break;
        }
        algaearm.set(power);
        debug();

        switch (algaeIntakeState) {
            case ALGAE_IDLE:
                Apower = 0.0;
            break;
            
            case ALGAE_HOLD:
                Apower = -0.35;
            break;

            case ALGAE_EJECT:
                // if (ejectCount < EJECT_COUNTS){
                //     ejectCount++;
                //     Apower = EJECT_POWER;
                // } else {
                //     ejectCount = 0;
                //     Apower = 0;
                // }
                Apower = EJECT_POWER;
            break;

            case ALGAE_INTAKE:
                // if (intakeCount < INTAKE_COUNTS){
                //     intakeCount++;
                //     Apower = INTAKE_POWER;
                // } else {
                //     intakeCount = 0;
                //     Apower = 0;
                // }
                Apower = INTAKE_POWER;
            break;
        }
        algaeintakeeject.set(Apower);
        debug();
    }   

    public void debug(){
        Common.dashStr("AlgaeArm: algaeArmState", algaeArmState.toString());
        Common.dashStr("AlgaeArm: algaeIntakeState", algaeIntakeState.toString());
        Common.dashNum("AlgaeArm: power", power);
        Common.dashNum("AlgaeArm: Apower", Apower);
        Common.dashBool("AlgaeArm: algaeArmOutLimit", algaeArmOut());
        Common.dashBool("AlgaeArm: algaeArmOutHome", algaeArmHome());
    }
}
