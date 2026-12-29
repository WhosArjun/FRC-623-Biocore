package first.robot.subsystems;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.StaticBrake;

import org.wpilib.command2.SubsystemBase;

public class Shooter extends SubsystemBase{
    public TalonFX shooterMotor;
    public TalonFX indexMotor;
    public TalonFX shooter2Motor;

    public Shooter(int shooterMotorID, int indexMotorID, int shooter2MotorID, CANBus canbus){
        this.shooterMotor = new TalonFX(shooterMotorID, canbus);
        this.indexMotor = new TalonFX(indexMotorID, canbus);
        this.shooter2Motor = new TalonFX(shooter2MotorID, canbus);
        this.shooterMotor.setControl(new CoastOut());
        this.indexMotor.setControl(new StaticBrake());
        this.shooter2Motor.setControl(new CoastOut());
    }
}
