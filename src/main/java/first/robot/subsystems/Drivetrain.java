package first.robot.subsystems;

import java.io.File;

import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Filesystem;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import first.robot.constants.DriverConstants;
import swervelib.commands3.SwerveParser;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;

public class Drivetrain implements Mechanism {
    private final Field2d m_field = new Field2d();
    //Make swervePoseEstimator
    public final SwerveDrive swerveDrive;

    public Drivetrain() {
        try {
            SwerveDriveConfig config = new SwerveDriveConfig().withMechanism(this).withStartingPose(new Pose2d());
            swerveDrive = SwerveParser.createSwerveDrive(new File(Filesystem.getDeployDirectory(), "swerve"),config);
        } catch (Exception e) {
            e.printStackTrace();
            throw new RuntimeException("67 yanis");
        }
        configureAuto();
    }

    private void configureAuto() {
        RobotConfig config;
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
            throw new RuntimeException("Failed to grab Pathplanner", e);
        }

        // TODO: Uncomment once PathPlannerLib releases a Commands v3 (Mechanism) compatible alpha
        /*
        AutoBuilder.configure(
            swerveDrive::getPose,
            swerveDrive::resetOdometry,
            swerveDrive::getRobotRelativeSpeed,
            (speeds, feedforwards) -> swerveDrive.setRobotRelativeChassisSpeeds(speeds, feedforwards.linearForces()),
            new PPHolonomicDriveController(
                new PIDConstants(5.0, 0.0, 0.0),
                new PIDConstants(5.0, 0.0, 0.0)
            ),
            config,
            () -> MatchState.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
            this
        );
        */
    }

    public double getHeadingError() {
        Pose2d robot = swerveDrive.getPose();
        Translation2d target = pickTarget();
        // dy and dx are the differences in the x and y coordinates between the robot and the target
        double dx = target.getX() - robot.getX();
        double dy = target.getY() - robot.getY();
        // Find the angle to the target using atan2, then convert to degrees
        double targetAngle = Math.toDegrees(Math.atan2(dy, dx));
        double robotAngle = robot.getRotation().getDegrees();
        // Comparing the error to where we are actually pointing
        return MathUtil.inputModulus(targetAngle - robotAngle, -180, 180);
    }

    public double distance() {
        Pose2d currentPose = swerveDrive.getPose();
        double x = currentPose.getX();
        double y = currentPose.getY();
        if (MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED) {
            return Math.hypot(x - DriverConstants.blueHub.getX(), y - DriverConstants.blueHub.getY());
        } else {
            return Math.hypot(x - DriverConstants.redHub.getX(), y - DriverConstants.redHub.getY());
        }
    }

    public double hubAngle() {
        Pose2d currentPose = swerveDrive.getPose();
        double x = currentPose.getX();
        double y = currentPose.getY();
        return Math.toDegrees(Math.atan((y - DriverConstants.redHub.getY()) / (x - DriverConstants.redHub.getX())) % 360);
    }

    public Translation2d pickTarget() {
        Pose2d pose = swerveDrive.getPose();
        if (MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED) {
            if (pose.getX() > 11.99) { // red alliance and in alliance zone
                return DriverConstants.redHub;
            } else if (pose.getY() > 4.03) { // red alliance and not in alliance zone
                return DriverConstants.redPassUp;
            } else {
                return DriverConstants.redPassDown;
            }
        } else {
            if (pose.getX() < 4.55) { // blue alliance and in alliance zone
                return DriverConstants.blueHub;
            } else if (pose.getY() > 4.03) { // blue alliance and not in alliance zone
                return DriverConstants.bluePassUp;
            } else {
                return DriverConstants.bluePassDown;
            }
        }
    }

    public double regression(){
      double[] function = {33.37143, 9.48571};//0th coeff, 1st, 2nd, etc
      // double distance = distance();
      double distance = distance();
      double sum = 0;
      for(int i = 0;i < function.length; i++){
        sum += function[i]*Math.pow(distance,i);
      }
      return sum;
    }

    public Rotation2d getGyroRotation() {
        return swerveDrive.getRotation();
    }

    public void addVisionMeasurement(Pose2d pose, double timestamp, double stdDev) {
        swerveDrive.addVisionMeasurement(pose, timestamp, VecBuilder.fill(stdDev, stdDev, stdDev));
    }

    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    public void resetPose(Pose2d pose) {
        swerveDrive.resetOdometry(pose);
    }

    public ChassisVelocities getRobotRelativeSpeeds() {
        return swerveDrive.getRobotRelativeSpeed();
    }

    public void periodic() {
        m_field.setRobotPose(swerveDrive.getPose());
    }
}
