package frc.robot.subsystems;

import au.grapplerobotics.LaserCan;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.MedianFilter;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

public class AprilTagAlignmentSubsystem extends SubsystemBase {
    // ===== HARDWARE CONFIGURATION =====
    private static final int LASERCAN_ID = 1;
    private static final String LIMELIGHT_NAME = "limelight";
    
    // ===== ALIGNMENT CONSTANTS =====
    private static final double TARGET_DISTANCE_METERS = 0.5; // Default target distance
    
    // Rotation PID
    private static final double ROTATION_KP = 0.1;
    private static final double ROTATION_KI = 0.0;
    private static final double ROTATION_KD = 0.01;
    private static final double ROTATION_TOLERANCE_DEG = 2.0;
    
    // Forward/Distance PID
    private static final double FORWARD_KP = 2.0;
    private static final double FORWARD_KI = 0.0;
    private static final double FORWARD_KD = 0.1;
    private static final double DISTANCE_TOLERANCE_M = 0.05;
    
    // Speed limits
    private static final double MAX_ROTATION_SPEED = 3.0; // rad/s
    private static final double MAX_FORWARD_SPEED = 2.0; // m/s
    
    // LaserCAN configuration
    private static final int LASER_MEDIAN_FILTER_SIZE = 5;
    
    // Hardware
    private final LaserCan m_laserCan;
    private final CommandSwerveDrivetrain m_drivetrain;
    
    // PID Controllers
    private final PIDController m_rotationController;
    private final PIDController m_forwardController;
    
    // Filtering
    private final MedianFilter m_distanceFilter;
    
    // State
    private boolean m_hasValidTarget = false;
    private boolean m_hasValidLaser = false;
    private double m_targetDistance = 0.0;
    private double m_targetTx = 0.0;
    private double m_targetTy = 0.0;
    private double m_targetArea = 0.0;
    private int m_targetFiducialId = -1;
    private double m_pipelineLatency = 0.0;
    private double m_captureLatency = 0.0;
    private int m_currentPipeline = 0;
    private String m_laserStatus = "Unknown";
    private double m_laserAmbient = 0.0;
    private double m_lastLaserTime = 0.0;
    
    // Pose estimation
    private double m_poseX = 0.0;
    private double m_poseY = 0.0;
    private double m_poseRotation = 0.0;
    private int m_poseTagCount = 0;
    private double m_poseAvgDist = 0.0;
    private double m_poseTagSpan = 0.0;
    private double m_poseAmbiguity = 0.0;
    
    // NetworkTables Publishers - Main Tab
    private final NetworkTable m_visionTable;
    private final BooleanPublisher m_hasTargetPub;
    private final BooleanPublisher m_validPosePub;
    private final BooleanPublisher m_laserValidPub;
    private final DoublePublisher m_txPub;
    private final DoublePublisher m_tyPub;
    private final DoublePublisher m_laserDistMPub;
    private final DoublePublisher m_laserDistMmPub;
    
    // NetworkTables Publishers - Pose Tab
    private final NetworkTable m_poseTable;
    private final DoublePublisher m_poseXPub;
    private final DoublePublisher m_poseYPub;
    private final DoublePublisher m_poseRotationPub;
    private final DoublePublisher m_poseTagCountPub;
    private final DoublePublisher m_poseAvgDistPub;
    private final DoublePublisher m_poseTagSpanPub;
    private final DoublePublisher m_poseAmbiguityPub;
    private final DoublePublisher m_posePrimaryIdPub;
    
    // NetworkTables Publishers - Auto-Align Tab
    private final NetworkTable m_autoAlignTable;
    private final BooleanPublisher m_isAlignedPub;
    private final BooleanPublisher m_rotationDonePub;
    private final BooleanPublisher m_distanceDonePub;
    private final DoublePublisher m_rotationErrorPub;
    private final DoublePublisher m_distanceErrorPub;
    
    // NetworkTables Publishers - Debug Tab
    private final NetworkTable m_debugTable;
    private final DoublePublisher m_debugPipelinePub;
    private final DoublePublisher m_debugLatencyPipelinePub;
    private final DoublePublisher m_debugLatencyCapturePub;
    private final StringPublisher m_debugLaserStatusPub;
    private final DoublePublisher m_debugLaserAmbientPub;
    private final DoublePublisher m_debugLaserTimeSincePub;
    
    public AprilTagAlignmentSubsystem(CommandSwerveDrivetrain drivetrain) {
        m_drivetrain = drivetrain;
        m_laserCan = new LaserCan(LASERCAN_ID);
        
        // LaserCAN is ready to use with default configuration
        
        // Initialize PID controllers
        m_rotationController = new PIDController(ROTATION_KP, ROTATION_KI, ROTATION_KD);
        m_rotationController.setTolerance(ROTATION_TOLERANCE_DEG);
        m_rotationController.enableContinuousInput(-180, 180);
        
        m_forwardController = new PIDController(FORWARD_KP, FORWARD_KI, FORWARD_KD);
        m_forwardController.setTolerance(DISTANCE_TOLERANCE_M);
        
        // Initialize filter
        m_distanceFilter = new MedianFilter(LASER_MEDIAN_FILTER_SIZE);
        
        // Setup NetworkTables matching Elastic Dashboard config
        NetworkTableInstance inst = NetworkTableInstance.getDefault();
        
        // Main Tab - /SmartDashboard/Vision/*
        m_visionTable = inst.getTable("SmartDashboard/Vision");
        m_hasTargetPub = m_visionTable.getBooleanTopic("HasTarget").publish();
        m_validPosePub = m_visionTable.getBooleanTopic("ValidPose").publish();
        m_laserValidPub = m_visionTable.getBooleanTopic("LaserValid").publish();
        m_txPub = m_visionTable.getDoubleTopic("TX").publish();
        m_tyPub = m_visionTable.getDoubleTopic("TY").publish();
        m_laserDistMPub = m_visionTable.getDoubleTopic("LaserDist_m").publish();
        m_laserDistMmPub = m_visionTable.getDoubleTopic("LaserDist_mm").publish();
        
        // Pose Tab - /SmartDashboard/Vision/Pose/*
        m_poseTable = inst.getTable("SmartDashboard/Vision/Pose");
        m_poseXPub = m_poseTable.getDoubleTopic("X").publish();
        m_poseYPub = m_poseTable.getDoubleTopic("Y").publish();
        m_poseRotationPub = m_poseTable.getDoubleTopic("Rotation").publish();
        m_poseTagCountPub = m_poseTable.getDoubleTopic("TagCount").publish();
        m_poseAvgDistPub = m_poseTable.getDoubleTopic("AvgDist").publish();
        m_poseTagSpanPub = m_poseTable.getDoubleTopic("TagSpan").publish();
        m_poseAmbiguityPub = m_poseTable.getDoubleTopic("Ambiguity").publish();
        m_posePrimaryIdPub = m_poseTable.getDoubleTopic("PrimaryID").publish();
        
        // Auto-Align Tab - /SmartDashboard/AutoAlign/*
        m_autoAlignTable = inst.getTable("SmartDashboard/AutoAlign");
        m_isAlignedPub = m_autoAlignTable.getBooleanTopic("IsAligned").publish();
        m_rotationDonePub = m_autoAlignTable.getBooleanTopic("RotationDone").publish();
        m_distanceDonePub = m_autoAlignTable.getBooleanTopic("DistanceDone").publish();
        m_rotationErrorPub = m_autoAlignTable.getDoubleTopic("RotationError").publish();
        m_distanceErrorPub = m_autoAlignTable.getDoubleTopic("DistanceError").publish();
        
        // Debug Tab - /SmartDashboard/Vision/Debug/*
        m_debugTable = inst.getTable("SmartDashboard/Vision/Debug");
        m_debugPipelinePub = m_debugTable.getDoubleTopic("Pipeline").publish();
        m_debugLatencyPipelinePub = m_debugTable.getDoubleTopic("Latency_Pipeline").publish();
        m_debugLatencyCapturePub = m_debugTable.getDoubleTopic("Latency_Capture").publish();
        m_debugLaserStatusPub = m_debugTable.getStringTopic("LaserStatus").publish();
        m_debugLaserAmbientPub = m_debugTable.getDoubleTopic("LaserAmbient").publish();
        m_debugLaserTimeSincePub = m_debugTable.getDoubleTopic("LaserTimeSince").publish();
    }
    
    @Override
    public void periodic() {
        // Update Limelight data
        m_hasValidTarget = LimelightHelpers.getTV(LIMELIGHT_NAME);
        
        if (m_hasValidTarget) {
            m_targetTx = LimelightHelpers.getTX(LIMELIGHT_NAME);
            m_targetTy = LimelightHelpers.getTY(LIMELIGHT_NAME);
            m_targetArea = LimelightHelpers.getTA(LIMELIGHT_NAME);
            m_targetFiducialId = (int) LimelightHelpers.getFiducialID(LIMELIGHT_NAME);
        }
        
        // Update Limelight latencies and pipeline
        m_pipelineLatency = LimelightHelpers.getLatency_Pipeline(LIMELIGHT_NAME);
        m_captureLatency = LimelightHelpers.getLatency_Capture(LIMELIGHT_NAME);
        m_currentPipeline = (int) LimelightHelpers.getCurrentPipelineIndex(LIMELIGHT_NAME);
        
        // Update pose estimation
        PoseEstimate poseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(LIMELIGHT_NAME);
        if (poseEstimate != null && poseEstimate.tagCount > 0) {
            m_poseX = poseEstimate.pose.getX();
            m_poseY = poseEstimate.pose.getY();
            m_poseRotation = poseEstimate.pose.getRotation().getDegrees();
            m_poseTagCount = poseEstimate.tagCount;
            m_poseAvgDist = poseEstimate.avgTagDist;
            m_poseTagSpan = poseEstimate.tagSpan;
            
            // Calculate ambiguity from raw fiducials
            if (poseEstimate.rawFiducials != null && poseEstimate.rawFiducials.length > 0) {
                m_poseAmbiguity = poseEstimate.rawFiducials[0].ambiguity;
            }
        }
        
        // Update LaserCAN measurement
        LaserCan.Measurement measurement = m_laserCan.getMeasurement();
        if (measurement != null) {
            m_hasValidLaser = measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT;
            
            if (m_hasValidLaser) {
                m_targetDistance = m_distanceFilter.calculate(measurement.distance_mm / 1000.0);
                m_lastLaserTime = Timer.getFPGATimestamp();
            }
            
            m_laserAmbient = measurement.ambient;
            m_laserStatus = getStatusString(measurement.status);
        }
        
        // Publish all telemetry
        publishTelemetry();
    }
    
    private void publishTelemetry() {
        // Main Tab
        m_hasTargetPub.set(m_hasValidTarget);
        m_validPosePub.set(m_poseTagCount > 0);
        m_laserValidPub.set(m_hasValidLaser);
        m_txPub.set(m_targetTx);
        m_tyPub.set(m_targetTy);
        m_laserDistMPub.set(m_targetDistance);
        m_laserDistMmPub.set(m_targetDistance * 1000.0);
        
        // Pose Tab
        m_poseXPub.set(m_poseX);
        m_poseYPub.set(m_poseY);
        m_poseRotationPub.set(m_poseRotation);
        m_poseTagCountPub.set(m_poseTagCount);
        m_poseAvgDistPub.set(m_poseAvgDist);
        m_poseTagSpanPub.set(m_poseTagSpan);
        m_poseAmbiguityPub.set(m_poseAmbiguity);
        m_posePrimaryIdPub.set(m_targetFiducialId);
        
        // Auto-Align Tab
        boolean rotationDone = m_rotationController.atSetpoint();
        boolean distanceDone = m_forwardController.atSetpoint();
        m_isAlignedPub.set(rotationDone && distanceDone);
        m_rotationDonePub.set(rotationDone);
        m_distanceDonePub.set(distanceDone);
        m_rotationErrorPub.set(m_targetTx);
        m_distanceErrorPub.set(m_targetDistance - TARGET_DISTANCE_METERS);
        
        // Debug Tab
        m_debugPipelinePub.set(m_currentPipeline);
        m_debugLatencyPipelinePub.set(m_pipelineLatency);
        m_debugLatencyCapturePub.set(m_captureLatency);
        m_debugLaserStatusPub.set(m_laserStatus);
        m_debugLaserAmbientPub.set(m_laserAmbient);
        m_debugLaserTimeSincePub.set(Timer.getFPGATimestamp() - m_lastLaserTime);
    }
    
    private String getStatusString(int status) {
        switch (status) {
            case LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT:
                return "Valid";
            case LaserCan.LASERCAN_STATUS_OUT_OF_BOUNDS:
                return "Out of Bounds";
            case LaserCan.LASERCAN_STATUS_NOISE_ISSUE:
                return "Noise Issue";
            default:
                return "Unknown (" + status + ")";
        }
    }
    
    /**
     * Command to align and drive to the target distance
     * This is the main command for Y button binding
     */
    public Command alignAndDriveToTarget() {
        return run(() -> {
            if (!m_hasValidTarget || !m_hasValidLaser) {
                m_drivetrain.setControl(new com.ctre.phoenix6.swerve.SwerveRequest.Idle());
                return;
            }
            
            // Calculate rotation speed
            double rotationSpeed = m_rotationController.calculate(m_targetTx, 0.0);
            rotationSpeed = Math.max(-MAX_ROTATION_SPEED, Math.min(MAX_ROTATION_SPEED, rotationSpeed));
            
            // Calculate forward speed
            double forwardSpeed = -m_forwardController.calculate(m_targetDistance, TARGET_DISTANCE_METERS);
            forwardSpeed = Math.max(-MAX_FORWARD_SPEED, Math.min(MAX_FORWARD_SPEED, forwardSpeed));
            
            // Apply control
            m_drivetrain.setControl(
                new com.ctre.phoenix6.swerve.SwerveRequest.RobotCentric()
                    .withVelocityX(forwardSpeed)
                    .withVelocityY(0)
                    .withRotationalRate(rotationSpeed)
            );
        })
        .finallyDo(() -> {
            m_drivetrain.setControl(new com.ctre.phoenix6.swerve.SwerveRequest.Idle());
            resetControllers();
        })
        .withName("AlignAndDriveToTarget");
    }
    
    /**
     * Resets the PID controllers
     */
    public void resetControllers() {
        m_rotationController.reset();
        m_forwardController.reset();
    }
    
    /**
     * Returns true if both rotation and distance are at setpoint
     */
    public boolean isAligned() {
        return m_rotationController.atSetpoint() && m_forwardController.atSetpoint();
    }
    
    /**
     * Returns true if a valid AprilTag target is detected
     */
    public boolean hasValidTarget() {
        return m_hasValidTarget;
    }
    
    /**
     * Returns true if LaserCAN has a valid measurement
     */
    public boolean hasValidLaser() {
        return m_hasValidLaser;
    }
    
    /**
     * Gets the current distance to target from LaserCAN
     */
    public double getTargetDistance() {
        return m_targetDistance;
    }
    
    /**
     * Gets the horizontal offset to the target in degrees
     */
    public double getTargetTx() {
        return m_targetTx;
    }
    
    /**
     * Gets the current fiducial ID
     */
    public int getFiducialId() {
        return m_targetFiducialId;
    }
    
    public void closePublishers() {
        // Close all publishers
        m_hasTargetPub.close();
        m_validPosePub.close();
        m_laserValidPub.close();
        m_txPub.close();
        m_tyPub.close();
        m_laserDistMPub.close();
        m_laserDistMmPub.close();
        m_poseXPub.close();
        m_poseYPub.close();
        m_poseRotationPub.close();
        m_poseTagCountPub.close();
        m_poseAvgDistPub.close();
        m_poseTagSpanPub.close();
        m_poseAmbiguityPub.close();
        m_posePrimaryIdPub.close();
        m_isAlignedPub.close();
        m_rotationDonePub.close();
        m_distanceDonePub.close();
        m_rotationErrorPub.close();
        m_distanceErrorPub.close();
        m_debugPipelinePub.close();
        m_debugLatencyPipelinePub.close();
        m_debugLatencyCapturePub.close();
        m_debugLaserStatusPub.close();
        m_debugLaserAmbientPub.close();
        m_debugLaserTimeSincePub.close();
    }
}