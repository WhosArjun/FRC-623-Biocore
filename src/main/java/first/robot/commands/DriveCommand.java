package first.robot.commands;

import static org.wpilib.units.Units.MetersPerSecond;

import java.util.HashSet;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.subsystems.Drivetrain;

public class DriveCommand extends Command{
    private Supplier<Boolean> autoShooter;
    private Drivetrain drivetrain;
    private DoubleSupplier xTranslationSupplier;
    private DoubleSupplier yTranslationSupplier;
    private DoubleSupplier thetaTranlationSupplier;
    private PIDController pidController;
    private PIDController thetaController;

    //DriveCommand constructor
    public DriveCommand(Drivetrain drivetrain, DoubleSupplier xTranslationSupplier, DoubleSupplier yTranslationSupplier,
                        DoubleSupplier thetaTranslationSupplier, Supplier<Boolean> autoShooter){
                            this.drivetrain = drivetrain;
                            this.xTranslationSupplier = xTranslationSupplier;
                            this.yTranslationSupplier = yTranslationSupplier;
                            this.thetaTranlationSupplier = thetaTranslationSupplier;
                            this.autoShooter = autoShooter;
                            pidController = new PIDController(0.072, 0, 0);
    }
    

    @Override
    public void initialize(){

    }

    @Override
    public void execute(){
        //Joystick controls
        double joystickX = xTranslationSupplier.getAsDouble(); 
        double joystickY = yTranslationSupplier.getAsDouble();
        double joystickTheta = thetaTranlationSupplier.getAsDouble();
        drivetrain.swerveDrive.setFieldRelativeChassisSpeeds(new ChassisVelocities(
            deadzone(xTranslationSupplier.getAsDouble(),0.05) * Math.abs(drivetrain.swerveDrive.getConfig().getMaximumChassisLinearVelocity().orElseThrow().in(MetersPerSecond)),
            deadzone(yTranslationSupplier.getAsDouble(),0.05) * Math.abs(drivetrain.swerveDrive.getConfig().getMaximumChassisLinearVelocity().orElseThrow().in(MetersPerSecond)),
            getThetaVelocity()
         )); 
    }

    public double getThetaVelocity(){
        if(autoShooter.get() == true){
            double thetaError = drivetrain.getHeadingError();
            double thetaOutput = pidController.calculate(thetaError, 0);
            return -thetaOutput; //test this
        }
        else{
            return deadzone(thetaTranlationSupplier.getAsDouble(),0.05) * Math.abs(drivetrain.swerveDrive.getConfig().getMaximumChassisLinearVelocity().orElseThrow().in(MetersPerSecond));
        }
    }

    public static double deadzone(double number, double deadband){ 
        if (Math.abs(number)<deadband){
            return 0;
        }
        return number;
    }
    

    public void end(boolean interrupted){
        
    }
    public boolean isFinished(){
        return false;
    }

    public boolean runsWhenDisabled(){
        return false;
    }
    @Override
    public Set<Subsystem> getRequirements(){
        HashSet<Subsystem> requirement = new HashSet<>();
        requirement.add(drivetrain);
        return requirement;
    }
}
