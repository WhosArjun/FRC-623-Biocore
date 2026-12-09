package first.robot.commands;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.kinematics.ChassisVelocities;
import first.robot.subsystems.Drivetrain;

public class DriveCommand implements Command {
    private final BooleanSupplier autoShooter;
    private final Drivetrain drivetrain;
    private final DoubleSupplier xTranslationSupplier;
    private final DoubleSupplier yTranslationSupplier;
    private final DoubleSupplier thetaTranslationSupplier;
    private final PIDController pidController;

    public DriveCommand(Drivetrain drivetrain,DoubleSupplier xTranslationSupplier,DoubleSupplier yTranslationSupplier,DoubleSupplier thetaTranslationSupplier,BooleanSupplier autoShooter) {
        this.drivetrain = drivetrain;
        this.xTranslationSupplier = xTranslationSupplier;
        this.yTranslationSupplier = yTranslationSupplier;
        this.thetaTranslationSupplier = thetaTranslationSupplier;
        this.autoShooter = autoShooter;
        this.pidController = new PIDController(0.075, 0, 0);
    }

    @Override
    public void run(Coroutine coroutine) {
        while (true) {
            double joystickX = xTranslationSupplier.getAsDouble();
            double joystickY = yTranslationSupplier.getAsDouble();
            double joystickTheta = thetaTranslationSupplier.getAsDouble();

            double maxLinearSpeed = Math.abs(
            drivetrain.swerveDrive.getConfig().getMaximumChassisLinearVelocity().orElse(MetersPerSecond.of(4.5)).in(MetersPerSecond));
            drivetrain.swerveDrive.setFieldRelativeChassisSpeeds(new ChassisVelocities(
                deadzone(joystickX, 0.05) * maxLinearSpeed,
                deadzone(joystickY, 0.05) * maxLinearSpeed,
                getThetaVelocity()
            ));
            coroutine.yield();
        }
    }

    public double getThetaVelocity() {
        if (autoShooter.getAsBoolean()) {
            double thetaError = drivetrain.getHeadingError();
            double thetaOutput = pidController.calculate(thetaError, 0);
            return -thetaOutput;
        } else {
            double maxAngularSpeed = Math.abs(
                drivetrain.swerveDrive.getConfig()
                    .getMaximumChassisAngularVelocity()
                    .orElse(RadiansPerSecond.of(2 * Math.PI))
                    .in(RadiansPerSecond)
            );
            return deadzone(thetaTranslationSupplier.getAsDouble(), 0.05) * maxAngularSpeed;
        }
    }

    public static double deadzone(double number, double deadband) {
        return Math.abs(number) < deadband ? 0 : number;
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of(drivetrain);
    }

    @Override
    public String name() {
        return "DriveCommand";
    }
}
