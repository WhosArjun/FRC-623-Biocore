package first.robot.subsystems;

import java.io.File;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Filesystem;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import first.robot.Constants;
import swervelib.commands2.SwerveParser;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.MathUtil;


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
      throw new RuntimeException("butter cookies");
    }

    visionEstimator = new SwerveDrivePoseEstimator(swerveDrive.getKinematics(),swerveDrive.getRotation(),swerveDrive.getModulePositions(),swerveDrive.getPose());
    m_field = swerveDrive.getField2d();
    configureAuto();
  }

   private void configureAuto(){
        RobotConfig config = null;
        try{
            config = RobotConfig.fromGUISettings();
        }
        catch(Exception e){
            throw new RuntimeException("Failed to grab Pathplanner");
        }


        AutoBuilder.configure(
            this::getPose,
            this::resetPose,
            this::getRobotRelativeSpeeds,
            this::driveRobotRelative,
            new PPHolonomicDriveController(
                new PIDConstants(5.0, 0.0, 0.0),
                new PIDConstants(5.0, 0.0, 0.0)
            ),
            config,
            () -> false,
            this

        );
    }

    public Pose2d getPose(){
        return visionEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d pose){
        swerveDrive.resetOdometry(pose);
        visionEstimator.resetPosition(getGyroRotation(), swerveDrive.getModulePositions(), pose);
    }

    public Rotation2d getGyroRotation(){
        return swerveDrive.getGyroRotation3d().toRotation2d();
    }

    public ChassisVelocities getRobotRelativeSpeeds() {
        return swerveDrive.getRobotRelativeSpeed();
    }

    public void driveRobotRelative(ChassisVelocities speeds) {
        swerveDrive.setRobotRelativeChassisSpeeds(speeds);
    }

    public Translation2d pickTarget(){
      Pose2d pose = visionEstimator.getEstimatedPosition();
      if(MatchState.getAlliance().get()==Alliance.RED){
        if(pose.getX()>11.99){ // red alliance and in alliance zone
          return Constants.redHub;
        }
        else if (pose.getY()>4.03){ // red alliance and not in alliance zone
          return Constants.redPassUp;
        }
        else {
          return Constants.redPassDown;
        }
      }
      else {
        if(pose.getX()<4.55){// blue alliance and in alliance zone
          return Constants.blueHub; 
        }
        else if (pose.getY()>4.03) {// blue alliance and not in alliance zone
          return Constants.bluePassUp;
        }
        else {
          return Constants.bluePassDown;
        }
      }
    }

    public double getHeadingError() {
        Pose2d robot = visionEstimator.getEstimatedPosition();
        Translation2d target = pickTarget();

        //dy and dx are the differences in the x and y coordinates between the robot and the target
        double dx = target.getX() - robot.getX();
        double dy = target.getY() - robot.getY();
        //Find the angle to the target using atan2, which returns the angle in radians between the positive x axis and the point (dx,dy), we then convert it to degrees
        double targetAngle = Math.toDegrees(Math.atan2(dy, dx));
        double robotAngle = robot.getRotation().getDegrees();
        //Comparing the error to where we are actually pointing 
        double error = MathUtil.inputModulus(targetAngle-robotAngle, -180,180);

        return error;
    }

    public double hubAngle() {
      Pose2d currentPose = visionEstimator.getEstimatedPosition();
      double x = currentPose.getX();
      double y = currentPose.getY();
      //Translation2d target
      double angleToHub = Math.toDegrees(Math.atan((y-Constants.redHub.getY())/(x-Constants.redHub.getX())) % 360);
      return angleToHub;
    }

    public double distance(){
        Pose2d currentPose = visionEstimator.getEstimatedPosition();
        double x = currentPose.getX();
        double y = currentPose.getY();
        if(MatchState.getAlliance().get()==Alliance.BLUE){
            return Math.sqrt(Math.pow((x-Constants.blueHub.getX()),2) + Math.pow((y-Constants.blueHub.getY()),2));
        }else{
            return Math.sqrt((x-Constants.redHub.getX())*(x-Constants.redHub.getX())+(y-Constants.redHub.getY())*(y-Constants.redHub.getY()));
        }
    }

    public double distanceToRPM(){
      double[] function = {33.37143, 9.48571};//0th coeff, 1st, 2nd, etc
      // double distance = distance();
      double distance = distance();
      double sum = 0;

      for(int i = 0;i < function.length; i++){
        sum += function[i]*Math.pow(distance,i);
      }

      return sum;
    }

    @Override
    public void periodic(){
        visionEstimator.update(getGyroRotation(), swerveDrive.getModulePositions());
        m_field.setRobotPose(visionEstimator.getEstimatedPosition());
    }

    public void zeroGyro(){
        swerveDrive.zeroGyro();
    }

    public void resetEverything(){
        resetPose(new Pose2d());
            resetEverything();
    }

    public String toString(){
        return "Drivetrain";
    }

    public void updateOdom(){
        visionEstimator.update(getGyroRotation(), swerveDrive.getModulePositions());
    }

    public void addVisionMeasurement(Pose2d pose, double timestamp, double stdDev){
        swerveDrive.addVisionMeasurement(pose, timestamp, VecBuilder.fill(stdDev,stdDev,stdDev));
    }


}
