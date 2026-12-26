package first.robot.subsystems;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;

import yams.commands2.swerve.SwerveDrive;

public class Drivetrain extends SubsystemBase{
    public SwerveDrive swerveDrive;
    public final SwerveDrivePoseEstimator visionEstimator;
    
}
