// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.objects.Motor;


public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  private final Motor leftMotor = new Motor(1, true);
  private final Motor rightMotor = new Motor(3, true);

  double drive_scale = 1;
  double turn_scale = 1;

  public Drivetrain() {
    config();
  }
  
  public void config() {
    leftMotor.setConfig(true, 1);
    rightMotor.setConfig(true, 1);
  }

  public void drive(double drive_speed, double turn_speed){
    double left_speed = drive_speed * drive_scale + turn_speed * turn_scale;
    double right_speed = drive_speed * drive_scale - turn_speed * turn_scale;

    double max_speed = Math.max(Math.abs(left_speed), Math.abs(right_speed));
    if (max_speed > 1) {
        left_speed /= max_speed;
        right_speed /= max_speed;
    }

    leftMotor.set(left_speed);
    rightMotor.set(right_speed);
  }
}
