// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;

import edu.wpi.first.math.geometry.Rotation2d;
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
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final Vision vision = new Vision();

    /* Path follower */
    private final SendableChooser<Command> autoChooser;

    // Auto-align constants
    private static final double AUTO_ALIGN_TARGET_DISTANCE = 1.0; // meters from tag
    private static final double AUTO_ALIGN_MAX_SPEED = 0.3; // 30% of max speed

    public RobotContainer() {
        autoChooser = AutoBuilder.buildAutoChooser("Tests");
        SmartDashboard.putData("Auto Mode", autoChooser);

        configureBindings();

        // Warmup PathPlanner to avoid Java pauses
        FollowPathCommand.warmupCommand().schedule();
    }

    private void configureBindings() {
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

        joystick.pov(0).whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(0.5).withVelocityY(0))
        );
        joystick.pov(180).whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(-0.5).withVelocityY(0))
        );

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // reset the field-centric heading on left bumper press
        joystick.leftBumper().onTrue(drivetrain.runOnce(() -> drivetrain.seedFieldCentric()));

        // RIGHT BUMPER: Auto-align to AprilTag at set distance
        joystick.rightBumper().whileTrue(createAutoAlignCommand());

        // RIGHT TRIGGER: Toggle Limelight LEDs
        joystick.rightTrigger(0.5).onTrue(
            vision.runOnce(() -> vision.setLEDsOn())
        ).onFalse(
            vision.runOnce(() -> vision.setLEDsPipelineControl())
        );

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    /**
     * Creates a command that automatically aligns the robot to face an AprilTag
     * and positions at a specific distance from it.
     * 
     * @return Command that performs auto-alignment
     */
    private Command createAutoAlignCommand() {
        return drivetrain.applyRequest(() -> {
            // Calculate alignment speeds
            double rotationSpeed = vision.calculateAlignmentRotation(MaxAngularRate * AUTO_ALIGN_MAX_SPEED);
            double forwardSpeed = vision.calculateAlignmentForward(AUTO_ALIGN_TARGET_DISTANCE, MaxSpeed * AUTO_ALIGN_MAX_SPEED);
            
            // Use robot-centric control for alignment
            return forwardStraight
                .withVelocityX(forwardSpeed)
                .withVelocityY(0)
                .withRotationalRate(rotationSpeed);
        })
        .beforeStarting(() -> {
            // Reset PID controllers when command starts
            vision.resetAlignmentControllers();
            System.out.println("Auto-align started");
        })
        .until(() -> {
            // End when aligned or lost target
            return vision.isAligned() || !vision.hasTarget();
        })
        .andThen(() -> {
            // Print result when done
            if (vision.isAligned()) {
                System.out.println("Auto-align complete - Target acquired!");
            } else {
                System.out.println("Auto-align ended - Target lost");
            }
        })
        .withName("Auto Align to Tag");
    }

    /**
     * Periodic method to update vision system with robot orientation
     * and add vision measurements to drivetrain pose estimator.
     * Call this from Robot.java robotPeriodic() or teleopPeriodic().
     */
    public void periodic() {
        // Update Limelight with current robot orientation for MegaTag2
        double currentYaw = drivetrain.getState().Pose.getRotation().getDegrees();
        vision.setRobotOrientation(currentYaw);
        
        // Add vision measurements if valid
        if (vision.isValidPoseEstimate()) {
            LimelightHelpers.PoseEstimate estimate = vision.getPoseEstimate();
            drivetrain.addVisionMeasurement(
                estimate.pose,
                estimate.timestampSeconds,
                vision.getPoseEstimateStdDevs()
            );
        }
        
        // Update debug values
        SmartDashboard.putBoolean("AutoAlign/IsAligned", vision.isAligned());
        SmartDashboard.putNumber("AutoAlign/TargetDistance", AUTO_ALIGN_TARGET_DISTANCE);
    }

    public Command getAutonomousCommand() {
        /* Run the path selected from the auto chooser */
        return autoChooser.getSelected();
    }
}