package first.robot.subsystems;

import java.util.function.Supplier;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.hardware.TalonFX;

public class Intake extends SubsystemBase{
    public TalonFX intakeMotor;
    public TalonFX feederWheel;
    public Supplier<RobotState> robotStateSupplier;
    
    

    public Intake(int intakeWheelID, int feederWheelID, Supplier<RobotState> robotStateSupplier, CANBus canbus){
        this.intakeMotor = new TalonFX(intakeWheelID, canbus);
        this.feederWheel = new TalonFX(feederWheelID, canbus);
        this.robotStateSupplier = robotStateSupplier;
        this.intakeMotor.setControl(new CoastOut());
        this.feederWheel.setControl(new CoastOut());
        intakeMotor.setPosition(1,1.0);

        TalonFXConfiguration configs = new TalonFXConfiguration();
        var mm = configs.MotionMagic;
        mm.MotionMagicCruiseVelocity = 15;
        mm.MotionMagicAcceleration = 7;
        mm.MotionMagicJerk = 0;
        var slot0 = configs.Slot0;
        slot0.kP = 3;
        slot0.kV = 0.0;
        slot0.kS = 0.0;

        intakeMotor.getConfigurator().apply(configs);
    }
}
