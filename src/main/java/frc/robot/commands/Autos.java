// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Drivetrain;

public class Autos {
    private final AutoFactory factory;
    private final Drivetrain drivetrain;

  public Autos(Drivetrain drivetrain) {
    this.drivetrain = drivetrain;
    factory = new AutoFactory(
      () -> drivetrain.getState().Pose,
      drivetrain::resetPose,
      drivetrain::followTrajectory,
      true,
      drivetrain);
  }
  public AutoRoutine AutoDrives() {
    AutoRoutine routine = factory.newRoutine("newPathAuto");
    AutoTrajectory path = routine.trajectory("NewPath");
    
    
    routine.active().onTrue(Commands.sequence(
      path.resetOdometry(),
      path.cmd(),
      Commands.runOnce(drivetrain::stop, drivetrain)));

    return routine;
  }
  
}
