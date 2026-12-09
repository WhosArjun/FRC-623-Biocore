// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import org.wpilib.math.geometry.Translation2d;

public final class DriverConstants {
  public static final int DRIVER_CONTROLLER_PORT = 0;

  public static final double MAX_SPEED = 6.7;
  public static final double MAX_FLYWHEEL_VOLTAGE = 8;
  public static final double MAX_INDEX_VOLTAGE = 6;
  public static final double INTAKE_DOWN_POSITION = 0;
  public static final double INTAKE_UP = 12;

  public static Translation2d redHub = new Translation2d(11.901, 4.021);
  public static Translation2d blueHub = new Translation2d(4.6116,4.021);

  public static Translation2d redPassUp = new Translation2d(14.2733333333, 6.456);
  public static Translation2d redPassDown = new Translation2d(14.2733333333, 1.614);
  public static Translation2d bluePassUp = new Translation2d(2.26666666667, 6.456);
  public static Translation2d bluePassDown = new Translation2d(2.26666666667, 1.614);
}
