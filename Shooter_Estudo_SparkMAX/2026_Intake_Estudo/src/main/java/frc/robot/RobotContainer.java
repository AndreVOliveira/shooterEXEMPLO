// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Shooter;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {
    private final CommandXboxController joystick = new CommandXboxController(0);
    private Shooter shooter = new Shooter();
  public RobotContainer() {
    configureBindings();
  }
  private void configureBindings() {
    new Trigger( () -> joystick.y().getAsBoolean())
    .whileTrue(new RunCommand(
      () -> shooter.setVortex(0.2), shooter))
    .onFalse(new RunCommand(
      () -> shooter.setVortex(0.0), shooter));
  }

  
}
