package frc.robot.subsystems;

import java.util.function.Supplier;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;
import frc.robot.Constants;

public class CoralArm extends SubsystemBase {

    /** Motor Configuration */
    private SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(
                    Constants.coralArmPID.kP,
                    Constants.coralArmPID.kI,
                    Constants.coralArmPID.kD,
                    Constants.coralArmMaxVel,
                    Constants.coralArmMaxAccel)
            .withSimClosedLoopController(
                    Constants.coralArmPID.kP,
                    Constants.coralArmPID.kI,
                    Constants.coralArmPID.kD,
                    Constants.coralArmMaxVel,
                    Constants.coralArmMaxAccel)
            .withFeedforward(Constants.coralArmFF)
            .withSimFeedforward(Constants.coralArmFF)
            .withTelemetry(getName() + " Motor", TelemetryVerbosity.HIGH)
            .withIdleMode(MotorMode.BRAKE)
            .withStatorCurrentLimit(Constants.coralArmMaxCurrent)
            .withClosedLoopRampRate(Constants.coralArmRampRate)
            .withOpenLoopRampRate(Constants.coralArmRampRate);

    /** Motor Controller Initialization */
    private SparkFlex sparkFlex = new SparkFlex(
            Constants.coralArmMotorID,
            MotorType.kBrushless);

    /** Smart Motor COntroller Initialization */
    private SmartMotorController motor = new SparkWrapper(
            sparkFlex, DCMotor.getNeoVortex(1), motorConfig);

    /** Arm Mechanism Configuration */
    private ArmConfig armConfig = new ArmConfig(motor)
            .withSoftLimits(
                    Constants.coralArmMinPos,
                    Constants.coralArmMaxPos)
            .withHardLimit(
                    Constants.coralArmMinPos,
                    Constants.coralArmMaxPos)
            .withStartingPosition(Constants.coralArmStartPos)
            .withLength(Constants.coralArmLength)
            .withMass(Constants.coralArmMass)
            .withTelemetry(getName(), null);

    /** Arm Mechanism Initialization */
    private Arm arm = new Arm(armConfig);

    /********************/
    /* Periodic Methods */
    /********************/

    /**
     * Updates telemetry
     */
    @Override
    public void periodic() {
        arm.updateTelemetry();
    }

    /**
     * Updates simulation
     */
    @Override
    public void simulationPeriodic() {
        arm.simIterate();
    }

    /*****************************/
    /* Command Factories Methods */
    /*****************************/

    /**
     * Gets a command to move to a position
     * @param pos   position to move to
     * @return  command to move to a position
     */
    public Command setPosCmd(Angle pos) {
        return arm.setAngle(pos);
    }

    /**
     * Gets a command to control the motor with a given voltage supplier
     * @param volts voltage supplier
     * @return  command to control the motor with a given voltage supplier
     */
    public Command setVoltCmd(Supplier<Voltage> volts) {
        return arm.setVoltage(volts);
    }

    /**
     * 
     * @param volts
     * @return
     */
    public Command setVoltCmd(Voltage volts) {
        return arm.setVoltage(volts);
    }

    public Command sysIDCmd() {
        return arm.sysId(
                Constants.coralArmSysIDMaxVolt,
                Constants.coralArmSysIDVoltStep,
                Constants.coralArmSysIDDuration);
    }
}
