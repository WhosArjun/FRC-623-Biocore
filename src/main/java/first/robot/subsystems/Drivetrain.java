package first.robot.subsystems;

import java.io.File;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Filesystem;
import swervelib.commands2.SwerveParser;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;

public class Drivetrain extends SubsystemBase {
  public SwerveDrive swerveDrive;
  public final SwerveDrivePoseEstimator visionEstimator;
  private final Field2d m_field;

  public Drivetrain() {
    var config = new SwerveDriveConfig().withSubsystem(this).withStartingPose(new Pose2d(0, 0, Rotation2d.ZERO));
    try {
      swerveDrive = SwerveParser.createSwerveDrive(new File(Filesystem.getDeployDirectory(), "swerve"), config);
    } catch (Exception e) {
      e.printStackTrace();
      throw new RuntimeException("67 yams");
    }

    visionEstimator = new SwerveDrivePoseEstimator(swerveDrive.getKinematics(),swerveDrive.getRotation(),swerveDrive.getModulePositions(),swerveDrive.getPose());
    m_field = swerveDrive.getField2d();
  }

}
