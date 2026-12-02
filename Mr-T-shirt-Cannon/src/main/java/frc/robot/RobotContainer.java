// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Subsystems.Drivetrain;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.Commands.DriveWithGamepad;

public class RobotContainer {
  private final Drivetrain m_Drivetrain = new Drivetrain();
  private final XboxController m_driverController = new XboxController(0);

  public RobotContainer() {
    m_Drivetrain.setDefaultCommand(new DriveWithGamepad(m_Drivetrain, m_driverController));
    configureBindings();
  }

  private void configureBindings() {}

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
