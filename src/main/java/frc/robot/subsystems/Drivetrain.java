package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;


import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.generated.CommandSwerveDrivetrain;
import frc.robot.generated.TunerConstants;

public class Drivetrain extends CommandSwerveDrivetrain {
    private static final double kMaxSpeed = TunerConstants.kSpeedAt12Volts.baseUnitMagnitude();

    public final SwerveRequest.FieldCentric fieldCentricDrive = new SwerveRequest.FieldCentric()
        //sets what the forward direction is
        .withDeadband(kMaxSpeed * 0.1)
        .withRotationalDeadband(0.1)
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

        private final Supplier<Double> inputX;
        private final Supplier<Double> inputY;
        private final Supplier<Double> inputRotation;

    public Drivetrain(CommandXboxController controller) {
        super(
            TunerConstants.DrivetrainConstants,
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight
        
        );

        this.inputX = () -> -controller.getLeftY();
        this.inputY = () -> -controller.getLeftX();
        this.inputRotation = () -> -controller.getRightX();
        headingController.enableContinuousInput(-Math.PI, Math.PI);

        SmartDashboard.putData("Field", field);
}

@Override
public void periodic() {
    super.periodic();   // keep this, it sets the alliance perspective
    field.setRobotPose(getState().Pose);
}

    // for choreo
    private final PIDController xController = new PIDController(10, 0, 0);
    private final PIDController yController = new PIDController(10, 0, 0);
    private final PIDController headingController = new PIDController(7, 0, 0);
    private final SwerveRequest.ApplyFieldSpeeds pathRequest = new SwerveRequest.ApplyFieldSpeeds();

    public void followTrajectory(SwerveSample sample) {
        var pose = getState().Pose;
        var speeds = sample.getChassisSpeeds();
        speeds.vxMetersPerSecond += xController.calculate(pose.getX(), sample.x);
        speeds.vyMetersPerSecond += yController.calculate(pose.getY(), sample.y);
        speeds.omegaRadiansPerSecond += headingController.calculate(pose.getRotation().getRadians(), sample.heading);
        setControl(pathRequest.withSpeeds(speeds)
                .withWheelForceFeedforwardsX(sample.moduleForcesX())
                .withWheelForceFeedforwardsY(sample.moduleForcesY()));
    }


    public Command driveCommand() {
        return run (() ->{
            setControl(fieldCentricDrive.withVelocityX(inputX.get() * kMaxSpeed)
            .withVelocityY(inputY.get() * kMaxSpeed)
            .withRotationalRate(inputRotation.get() * kMaxSpeed));
        
        });
    }
    public void stop() {
        setControl(fieldCentricDrive.withVelocityX(0)
                .withVelocityY(0)
                .withRotationalRate(0));
    }

    public Command zeroDirectionCommand() {
        //zero itself base on pigeon
        return runOnce(this::seedFieldCentric);
    }


    private final Field2d field = new Field2d();
}
