// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    // Pose estimation icin; SubsystemBase oldugu icin periodic() otomatik calisir
    private final Vision vision = new Vision(drivetrain);
    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Mode", autoChooser);

        configureBindings();
    }
//test test test
    private void configureBindings() {
        // X tuşu Gyro sıfırlama (Robot Disableddada çalışacak)
        // Gyro/poz sifirlama: ~0.5 sn MegaTag1 olcumu ortalamasi ile pozu ve yonu sahaya hizalar.
        // Tag yetersizse sadece yon sifirlanir (robotun onu karsi ittifak duvarina bakarken).
        joystick.x().onTrue(vision.seedPoseCommand());

        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(vision.seedPoseCommand());

        // R1 (sag bumper) basili tutulunca robot hedef konuma yavasca gider.
        joystick.rightBumper().whileTrue(driveToTargetPose());

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    // Hedef poz (DriveState/Pose): X=1.745m, Y=4.144m, Yaw=179.96deg
    private static final Pose2d TARGET_POSE = new Pose2d(1.745, 4.144, Rotation2d.fromDegrees(179.96));
    private static final double ALIGN_MAX_SPEED = 1.0;          // m/s (yavas)
    private static final double ALIGN_MAX_ANGULAR = Math.PI / 2; // rad/s
    private static final double POS_TOLERANCE = 0.03;            // m

    private Command driveToTargetPose() {
        final PIDController xPid = new PIDController(2.0, 0, 0);
        final PIDController yPid = new PIDController(2.0, 0, 0);
        final PIDController thetaPid = new PIDController(3.0, 0, 0);
        thetaPid.enableContinuousInput(-Math.PI, Math.PI);

        // Saha eksenlerinde mutlak hiz (alliance'dan bagimsiz, blue origin).
        final SwerveRequest.ApplyFieldSpeeds fieldSpeeds = new SwerveRequest.ApplyFieldSpeeds()
                .withDriveRequestType(DriveRequestType.Velocity);

        return drivetrain.applyRequest(() -> {
            Pose2d pose = drivetrain.getState().Pose;
            double vx = MathUtil.clamp(xPid.calculate(pose.getX(), TARGET_POSE.getX()), -ALIGN_MAX_SPEED, ALIGN_MAX_SPEED);
            double vy = MathUtil.clamp(yPid.calculate(pose.getY(), TARGET_POSE.getY()), -ALIGN_MAX_SPEED, ALIGN_MAX_SPEED);
            double omega = MathUtil.clamp(
                    thetaPid.calculate(pose.getRotation().getRadians(), TARGET_POSE.getRotation().getRadians()),
                    -ALIGN_MAX_ANGULAR, ALIGN_MAX_ANGULAR);

            if (pose.getTranslation().getDistance(TARGET_POSE.getTranslation()) < POS_TOLERANCE) {
                vx = 0;
                vy = 0;
            }
            return fieldSpeeds.withSpeeds(new ChassisSpeeds(vx, vy, omega));
        });
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
