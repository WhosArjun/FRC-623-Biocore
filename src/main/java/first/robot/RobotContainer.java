// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command2.Command;
import org.wpilib.driverstation.Joystick;

import first.robot.commands.DriveCommand;
import first.robot.subsystems.Drivetrain;


public class RobotContainer {
  //Buttonboards
  private final Joystick m_buttonboardA;
  private final Joystick m_buttonboardB;

  //Joystick
  private final Joystick m_Joystick;

  //Subsystems
  public final Drivetrain m_drivetrain;
  public final DriveCommand m_driveCommand;


  public RobotContainer() {
    m_buttonboardA = new Joystick(0);
    m_buttonboardB = new Joystick(2);
    m_Joystick = new Joystick(1);

    m_drivetrain = new Drivetrain();
    m_driveCommand = new DriveCommand(m_drivetrain,
                                      () -> {return -m_Joystick.getRawAxis(1);},
                                      () -> {return -m_Joystick.getRawAxis(0);},
                                      () -> {return -m_Joystick.getRawAxis(2);},
                                      () -> {return m_Joystick.getRawButton(4);}
                                    );
    configureBindings();
  }

  private void configureBindings() {
    m_drivetrain.setDefaultCommand(m_driveCommand);

  }


  public Command getAutonomousCommand() {
    return null;
  }
}
