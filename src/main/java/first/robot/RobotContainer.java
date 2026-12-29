// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Joystick;

import first.robot.Constants.OperatorConstants;
import first.robot.commands.Autos;
import first.robot.commands.DriveCommand;
import first.robot.commands.ExampleCommand;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.ExampleSubsystem;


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
    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link org.wpilib.command2.button.CommandGenericHID}'s
   * subclasses for {@link CommandGamepad Gamepad} gamepads or {@link
   * org.wpilib.command2.button.CommandJoystick Flight joysticks}.
   */
  private void configureBindings() {
    m_drivetrain.setDefaultCommand(m_driveCommand);
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`

    // Schedule `exampleMethodCommand` when the Gamepad's right face button is pressed,
    // cancelling on release.
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return null;
  }
}
