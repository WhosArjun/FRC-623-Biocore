// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.Joystick;
import org.wpilib.framework.OpModeRobot;

import first.robot.commands.DriveCommand;
import first.robot.constants.DriverConstants;
import first.robot.mechanisms.ExampleMechanism;
import first.robot.subsystems.Drivetrain;

public class Robot extends OpModeRobot {
  private final Drivetrain drivetrain = new Drivetrain();

  /* Underdeveloped drivetrain
  public final Joystick m_buttonboardA;
  public final Joystick m_buttonboardB;
  public final Joystick m_joystick;
  public final DriveCommand m_driveCommand; 

  Robot Constructor undeveloped
  public Robot(){
    m_buttonboardA = new Joystick(0);
    m_joystick = new Joystick(1);
    m_buttonboardB = new Joystick(2);

  }
  */

}
