package frc.robot;

// import com.ctre.phoenix6.configs.MotorOutputConfigs;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
// import com.ctre.phoenix6.hardware.TalonFX;
// import com.ctre.phoenix6.signals.InvertedValue;

//import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.DigitalInput;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
//import edu.wpi.first.wpilibj.AnalogInput;
//import edu.wpi.first.wpilibj.motorcontrol.Spark;

/**
 * A class to control the Coral intake in the 2019 robotics season.
 * 
 * @author Brewer FIRST Robotics Team 4564
 * @author Cooper Parlee
 */

public class Intake {

    //private AnalogInput irInput = new AnalogInput(Constants.ANA_IR_SENSOR);
    private final DigitalInput irInput = new DigitalInput(Constants.CORAL_Intake);
    private Spark CoralIntakeMotor = new Spark(Constants.CORAL_Intake_Motor_Channel);
    private Spark AlgaeIntakeMotor = new Spark(Constants.Algae_Intake_Motor_Channel);


    private final float maxPower = 1.0f;
    private final float loadingPower = 0.33f;   //.35f
    private final float ejectPower = .7f;  //Was 1.0f
    private final float ejectPowerLThree = .5f;  //Was 1.0f
    private final float ejectPowerLOne = .5f;
    private final float ejectPowerLTwo = .5f;  //Was 1.0f
    private final float ejectPowerLFour = .65f;  //Was .8, .85f
    private final float softEjectPower = 0.2f;
    private final double algaeEjectPower = 0.8;
    private final double algaeHoldingPower = 0.15;
    //private final float CoralLoadedInches = 5f;
    private final float loadedHoldPower = -0.2f;   //Was -.15
    private final int loadCycles = 20;
    private final int ejectCycles = 12;
    private final int irONcycles = 10;
    private final int irLOADcycles = 4;
    
    private double moreloadtime;

    public enum CargoStates {
        EMPTY,
        LOADING,
        MORE_LOAD,
        LOADED,
        EJECT,
        SOFT_EJECT
    }

    public enum AlgaeStates {
        STOPPED,
        SPINNING_OFF,   //Clearing algae from reef
        SPINNING_OUT;   //In case ball in robot
    }
    private CargoStates cargoState = CargoStates.EMPTY;
    private AlgaeStates algaeState = AlgaeStates.STOPPED;
    
    //private double infaredPreviousReading = 0;
    private int cycles = 0;
    private int ircycles = 0;
    private int irlocycles = 0;
    public int coralLevelTarget = 0;

    //Spark CoralIntakeMotor;
    // TalonFX CoralIntakeMotor;// = new TalonFX(43);
    
    public Intake ()
    {
        //this.CoralIntakeMotor = new TalonFX(41); // Positive motor power is out, negative is in.
        this.CoralIntakeMotor.setInverted(true);
        this.AlgaeIntakeMotor.setInverted(true);
        //var talonFXConfigurator = CoralIntakeMotor.getConfigurator();
		//var CoralIntakeMotorConfig = new MotorOutputConfigs();
		//CoralIntakeMotorConfig.Inverted = InvertedValue.CounterClockwise_Positive;
		//talonFXConfigurator.apply(CoralIntakeMotorConfig);
        //this.slider = slider;
    }

    public void init(){
        cargoState = CargoStates.EMPTY;
        algaeState = AlgaeStates.STOPPED;
        ircycles = 0;
        irlocycles = 0;
    }

    public void startIntake() {
        cargoState = CargoStates.LOADING;
    }

    public void targetCoralLevel(int level){
        if(level == 1){
            coralLevelTarget = 1;
        } else if(level == 2){
            coralLevelTarget = 2;
        } else if(level == 3){
            coralLevelTarget = 3;
        } else{
            coralLevelTarget = 4;
        }
    }

    public void cancelIntake() {
        if (cargoState == CargoStates.LOADING) {
            cargoState = CargoStates.EMPTY;
        }
        if(algaeState == AlgaeStates.SPINNING_OFF){
            algaeState = AlgaeStates.STOPPED;
        }
    }

    public void ejectCoral() {
        if(cargoState==CargoStates.LOADED){
            cargoState=CargoStates.EJECT;
        }
    }
    
    public void forceEjectCoral(){
    	cargoState=CargoStates.EJECT;
    }

    public void spinAlgaeMotor(){
        algaeState = AlgaeStates.SPINNING_OFF;
    }

    public void kickAlgaeOut(){
        algaeState = AlgaeStates.SPINNING_OUT;
    }

    public void stopAlgaeMotor(){
        algaeState = AlgaeStates.STOPPED;
    }


    /**
     * Updates the intake and does necessary checks for appropriate state
     */
    public void update ()
    {
        switch(algaeState)
        {
            case STOPPED:
                AlgaeIntakeMotor.set(0);
            break;

            case SPINNING_OFF:
                AlgaeIntakeMotor.set(algaeEjectPower);
            break;

            case SPINNING_OUT:
                AlgaeIntakeMotor.set(-algaeEjectPower);
            break;
        } 

        switch(cargoState)
        {
            case LOADING:  //Enable loading without coral present
                if(irInput.get()){
                    ircycles++;
                    setMotor(0);
                } else {
                    ircycles=0;
                    cargoState = CargoStates.EMPTY;
                }
                System.out.println(ircycles);
                if(ircycles>irONcycles){
                    ircycles=0;
                    cargoState = CargoStates.MORE_LOAD;
                }
                /*if(!irInput.get()){
                    setMotor(loadingPower);
                } else {
                    cargoState = CargoStates.MORE_LOAD;
                }*/
            break;
            case LOADED:
                if(irInput.get()){
                    setMotor(0);
                } else{
                    setMotor(loadedHoldPower);
                }
                irlocycles=0;
                //if(!getInfaredCheck()) //Waits for a load and then powers off motors.
                // if(!irInput.get())
                // {
                //     //cargoState = CargoStates.EMPTY;
                //     setMotor(0.0f);
                // }
            break;
            case MORE_LOAD:  //Complete load when coral is present
                setMotor(loadingPower);
                //ircycles = 0;
                // if (moreloadtime >  Common.time()) {
                //     //if (getInfaredCheck()) {
                //     if (irInput.get()) { ;
                //         cargoState = CargoStates.LOADED;
                //     } else {
                //         cargoState =CargoStates.EMPTY;
                //     }
                // }
                if(irInput.get() ){
                    irlocycles ++ ;
                }  else {
                    if (irlocycles>irLOADcycles) {
                        cargoState = CargoStates.LOADED;
                        setMotor(loadedHoldPower);
                    } else {
                        cargoState = CargoStates.EMPTY;
                    }
                }
            break;
            case EMPTY:
                irlocycles = 0;
                ircycles = 0;
                //if (getInfaredCheck()) {
                if (irInput.get()) {
                    //cargoState = CargoStates.MORE_LOAD;
                    cargoState = CargoStates.LOADING;
                }   
                setMotor(0.0f);
            break;
            case EJECT:
                if(coralLevelTarget == 1){
                    setMotor(ejectPowerLOne);
                }
                if(coralLevelTarget == 2){
                    setMotor(ejectPowerLTwo);
                }
                if(coralLevelTarget == 3){
                    setMotor(ejectPowerLThree);
                }
                if(coralLevelTarget == 4){
                    setMotor(ejectPowerLFour);
                }

                //if(!getInfaredCheck())
                if(!irInput.get())
                {
                    if(cycles < ejectCycles){
                        cycles++;
                    }
                    else {
                        cargoState = CargoStates.EMPTY;
                        cycles = 0;
                    }
                }
            break;
            case SOFT_EJECT:
                setMotor(softEjectPower);

                //if(!getInfaredCheck())
                if(!irInput.get())
                {
                    if(cycles < ejectCycles){
                        cycles++;
                    }
                    else {
                        cargoState = CargoStates.EMPTY;
                        cycles = 0;
                    }
                    
                }
            break;
        }
        debug();                    
    }

    public void debug(){
        SmartDashboard.putString("Intake state", getState().toString());
        //SmartDashboard.putNumber("IR inches", getInfaredInches());
        SmartDashboard.putBoolean("IR Sensor Output",irInput.get());
    }
    /**
     * Sets the motor power.
     * @param power the power you want to set the motor to.
     */
    public void setMotor(float power)
    {
        power = Math.max(Math.min(power, maxPower), -maxPower);

        CoralIntakeMotor.set(power);
        Common.dashNum("Intake: motor power", power);
    }

    /**
     * Returns the current state of the Coral intake.
     * @return enumerable state for Coral intake.
     */
    public CargoStates getState()
    {
        return cargoState;
    }
    
    /**
     * Returns the in inches value of the infared sensor.
     * @return inches.
     */
    /*public double getInfaredInches()
    {
        double reading = irInput.getValue() / 4 * 0.1 + infaredPreviousReading * 0.9;
        double inches = (-20.0 / 575.0) * reading + 20;
        

        if (inches < 0){
          inches = 0;
        }

        infaredPreviousReading = reading;
        return inches;
    } */
    /**
     * Checks if the infared sensor is within the range to be loaded with a Coral.
     * @return boolean for whether or not the intake is loaded.
     */
    /*public boolean getInfaredCheck()
    {
        if(getInfaredInches() <= CoralLoadedInches)
        {
            return true;
        }
        else
        {
            return false;
        }
    }*/

    /**
     * Returns the raw value of the infared sensor.
     * @return the current value of the infared sensor.
     */
    /* 
    public double getInfaredRaw()
    {
        return irInput.getValue();
    }
    */
    /**
     * Moves the Coral intake into loading mode.
     */
    /*private void toggleLoading(){
        if (cargoState == CargoStates.EMPTY){
            cargoState = CargoStates.LOADING;
        } 
        else if(cargoState == CargoStates.LOADING){
            cargoState = CargoStates.EMPTY;
        }
    }*/

    /**
     * Moves the state from empty to loading
     */
    public void startLoading() {
        if (cargoState == CargoStates.EMPTY){
            cargoState = CargoStates.LOADING;
        } 
    }

    /**
     * Returns the intake to to empty if in LOADING or MORE_LOAD state.
     */
    public void returnToEmpty() {
        if(cargoState == CargoStates.LOADING || cargoState == CargoStates.MORE_LOAD){
            cargoState = CargoStates.EMPTY;
        }
    }
    /**
     * Soft ejects the Coral if within the loaded state.
     */
    public void doSoftEject(){
        if(cargoState == CargoStates.LOADED){
            cargoState = CargoStates.SOFT_EJECT;
        }
    }
    /**
     * Ejects the Coral if within the loaded state.
     */
    public void doEject (){
        if(cargoState == CargoStates.LOADED){
            cargoState = CargoStates.EJECT;
        }
    }

    public void doMoreLoad() {
        if (cargoState == CargoStates.EMPTY || cargoState == CargoStates.LOADED) {
            this.moreloadtime = Common.time()+500;
            cargoState = CargoStates.MORE_LOAD;
        }
    }

    public boolean isComplete(){
        if(cargoState == CargoStates.EMPTY){
            return true;
        } else{
            return false;
        }
    }

    public boolean isLoaded(){
        if(cargoState == CargoStates.LOADED){
            return true;
        } else{
            return false;
        }
    }
}