package frc.robot.subsystems;

import au.grapplerobotics.ConfigurationFailedException;
import au.grapplerobotics.LaserCan;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

/**
 * Vision subsystem that handles Limelight 4 AprilTag tracking and LaserCAN distance measurement.
 * Provides robot localization using MegaTag2 and distance sensing capabilities.
 */
public class Vision extends SubsystemBase {
    
    // Limelight configuration
    private static final String LIMELIGHT_NAME = "limelight";
    
    // LaserCAN configuration
    private final LaserCan laserCan;
    private static final int LASERCAN_ID = 10; // Update this to match your CAN ID
    
    // Vision filtering constants
    private static final double MAX_POSE_AMBIGUITY = 0.2;
    private static final double MAX_TAG_DISTANCE = 4.5; // meters
    private static final int MIN_TAG_COUNT = 2;
    
    // Standard deviations for pose estimation (lower = more trust)
    // [x, y, theta] in meters and radians
    private static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(4.0, 4.0, 8.0);
    private static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 1.0);
    
    // LaserCAN measurement storage
    private double lastValidDistance = 0.0;
    private double lastMeasurementTime = 0.0;
    private static final double MEASUREMENT_TIMEOUT = 0.5; // seconds
    
    // Vision data storage
    private boolean hasValidTarget = false;
    private PoseEstimate latestPoseEstimate = null;
    
    // Auto-align PID controllers
    private final PIDController rotationController;
    private final PIDController forwardController;
    
    // Auto-align constants
    private static final double ROTATION_KP = 0.03;
    private static final double ROTATION_KI = 0.0;
    private static final double ROTATION_KD = 0.001;
    private static final double ROTATION_TOLERANCE = 1.0; // degrees
    
    private static final double FORWARD_KP = 1.5;
    private static final double FORWARD_KI = 0.0;
    private static final double FORWARD_KD = 0.05;
    private static final double DISTANCE_TOLERANCE = 0.05; // meters
    
    /**
     * Constructs a Vision subsystem with Limelight and LaserCAN.
     */
    public Vision() {
        // Initialize LaserCAN
        laserCan = new LaserCan(LASERCAN_ID);
        
        try {
            // Configure LaserCAN settings
            LaserCan.RangingMode rangingMode = LaserCan.RangingMode.SHORT;
            LaserCan.RegionOfInterest roi = new LaserCan.RegionOfInterest(8, 8, 16, 16);
            LaserCan.TimingBudget timingBudget = LaserCan.TimingBudget.TIMING_BUDGET_33MS;
            
            laserCan.setRangingMode(rangingMode);
            laserCan.setRegionOfInterest(roi);
            laserCan.setTimingBudget(timingBudget);
        } catch (ConfigurationFailedException e) {
            System.err.println("LaserCAN configuration failed: " + e.getMessage());
        }
        
        // Initialize PID controllers for auto-align
        rotationController = new PIDController(ROTATION_KP, ROTATION_KI, ROTATION_KD);
        rotationController.setTolerance(ROTATION_TOLERANCE);
        rotationController.enableContinuousInput(-180, 180);
        
        forwardController = new PIDController(FORWARD_KP, FORWARD_KI, FORWARD_KD);
        forwardController.setTolerance(DISTANCE_TOLERANCE);
        
        // Configure Limelight
        configureLimelight();
    }
    
    /**
     * Configures the Limelight with optimal settings for AprilTag tracking.
     */
    private void configureLimelight() {
        // Set LED mode to pipeline control
        LimelightHelpers.setLEDMode_PipelineControl(LIMELIGHT_NAME);
        
        // Set to AprilTag pipeline (adjust index as needed)
        LimelightHelpers.setPipelineIndex(LIMELIGHT_NAME, 0);
    }
    
    @Override
    public void periodic() {
        // Update Limelight data
        updateLimelightData();
        
        // Update LaserCAN data
        updateLaserCanData();
        
        // Update telemetry
        updateTelemetry();
    }
    
    /**
     * Updates Limelight AprilTag tracking data and pose estimates.
     */
    private void updateLimelightData() {
        // Check if we have valid targets
        hasValidTarget = LimelightHelpers.getTV(LIMELIGHT_NAME);
        
        if (hasValidTarget) {
            // Get MegaTag2 pose estimate (uses robot orientation for best accuracy)
            latestPoseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(LIMELIGHT_NAME);
        } else {
            latestPoseEstimate = null;
        }
    }
    
    /**
     * Updates LaserCAN distance measurement data.
     */
    private void updateLaserCanData() {
        LaserCan.Measurement measurement = laserCan.getMeasurement();
        
        if (measurement != null && measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT) {
            lastValidDistance = measurement.distance_mm / 1000.0; // Convert to meters
            lastMeasurementTime = Timer.getFPGATimestamp();
        }
    }
    
    /**
     * Updates telemetry data to NetworkTables for Elastic dashboard.
     */
    private void updateTelemetry() {
        // === CRITICAL STATUS (Main Tab) ===
        SmartDashboard.putBoolean("Vision/HasTarget", hasValidTarget);
        SmartDashboard.putBoolean("Vision/ValidPose", isValidPoseEstimate());
        SmartDashboard.putBoolean("Vision/LaserValid", isDistanceValid());
        
        // === TARGET INFO (Main Tab) ===
        SmartDashboard.putNumber("Vision/TX", LimelightHelpers.getTX(LIMELIGHT_NAME));
        SmartDashboard.putNumber("Vision/TY", LimelightHelpers.getTY(LIMELIGHT_NAME));
        SmartDashboard.putNumber("Vision/TA", LimelightHelpers.getTA(LIMELIGHT_NAME));
        
        // === DISTANCE (Main Tab) ===
        SmartDashboard.putNumber("Vision/LaserDist_m", getDistance());
        SmartDashboard.putNumber("Vision/LaserDist_mm", getDistance() * 1000);
        
        // === POSE ESTIMATE (Pose Tab) ===
        if (latestPoseEstimate != null) {
            SmartDashboard.putNumber("Vision/Pose/X", latestPoseEstimate.pose.getX());
            SmartDashboard.putNumber("Vision/Pose/Y", latestPoseEstimate.pose.getY());
            SmartDashboard.putNumber("Vision/Pose/Rotation", latestPoseEstimate.pose.getRotation().getDegrees());
            SmartDashboard.putNumber("Vision/Pose/TagCount", latestPoseEstimate.tagCount);
            SmartDashboard.putNumber("Vision/Pose/TagSpan", latestPoseEstimate.tagSpan);
            SmartDashboard.putNumber("Vision/Pose/AvgDist", latestPoseEstimate.avgTagDist);
            SmartDashboard.putNumber("Vision/Pose/AvgArea", latestPoseEstimate.avgTagArea);
            
            // Quality indicators
            if (latestPoseEstimate.rawFiducials != null && latestPoseEstimate.rawFiducials.length > 0) {
                SmartDashboard.putNumber("Vision/Pose/PrimaryID", latestPoseEstimate.rawFiducials[0].id);
                SmartDashboard.putNumber("Vision/Pose/Ambiguity", latestPoseEstimate.rawFiducials[0].ambiguity);
            }
        } else {
            SmartDashboard.putNumber("Vision/Pose/TagCount", 0);
        }
        
        // === AUTO-ALIGN (Auto-Align Tab) ===
        SmartDashboard.putBoolean("AutoAlign/IsAligned", isAligned());
        SmartDashboard.putNumber("AutoAlign/RotationError", rotationController.getPositionError());
        SmartDashboard.putNumber("AutoAlign/DistanceError", forwardController.getPositionError());
        SmartDashboard.putBoolean("AutoAlign/RotationDone", rotationController.atSetpoint());
        SmartDashboard.putBoolean("AutoAlign/DistanceDone", forwardController.atSetpoint());
        
        // === DIAGNOSTICS (Debug Tab) ===
        SmartDashboard.putNumber("Vision/Debug/Pipeline", LimelightHelpers.getCurrentPipelineIndex(LIMELIGHT_NAME));
        SmartDashboard.putNumber("Vision/Debug/Latency_Pipeline", LimelightHelpers.getLatency_Pipeline(LIMELIGHT_NAME));
        SmartDashboard.putNumber("Vision/Debug/Latency_Capture", LimelightHelpers.getLatency_Capture(LIMELIGHT_NAME));
        SmartDashboard.putNumber("Vision/Debug/LaserTimeSince", Timer.getFPGATimestamp() - lastMeasurementTime);
        
        // LaserCAN status
        LaserCan.Measurement measurement = laserCan.getMeasurement();
        if (measurement != null) {
            SmartDashboard.putNumber("Vision/Debug/LaserStatus", measurement.status);
            SmartDashboard.putNumber("Vision/Debug/LaserAmbient", measurement.ambient);
            
            String statusString = "Unknown";
            if (measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT) {
                statusString = "Valid";
            } else if (measurement.status == LaserCan.LASERCAN_STATUS_OUT_OF_BOUNDS) {
                statusString = "Out of Bounds";
            } else if (measurement.status == LaserCan.LASERCAN_STATUS_NOISE_ISSUE) {
                statusString = "Noise Issue";
            }
            SmartDashboard.putString("Vision/Debug/LaserStatus", statusString);
        }
    }
    
    /**
     * Sets the robot's orientation for MegaTag2 localization.
     * This should be called periodically with the robot's current heading from your drivetrain.
     * 
     * @param yaw Robot yaw in degrees (from gyro/drivetrain)
     */
    public void setRobotOrientation(double yaw) {
        LimelightHelpers.SetRobotOrientation(LIMELIGHT_NAME, yaw, 0, 0, 0, 0, 0);
    }
    
    /**
     * Gets the latest pose estimate from the Limelight.
     * Returns null if no valid estimate is available.
     * 
     * @return Latest PoseEstimate or null
     */
    public PoseEstimate getPoseEstimate() {
        return latestPoseEstimate;
    }
    
    /**
     * Checks if the current pose estimate is valid and reliable.
     * 
     * @return true if pose estimate passes quality checks
     */
    public boolean isValidPoseEstimate() {
        if (latestPoseEstimate == null || !hasValidTarget) {
            return false;
        }
        
        // Check tag count
        if (latestPoseEstimate.tagCount < 1) {
            return false;
        }
        
        // Check average tag distance
        if (latestPoseEstimate.avgTagDist > MAX_TAG_DISTANCE) {
            return false;
        }
        
        // Check ambiguity for single tag measurements
        if (latestPoseEstimate.tagCount == 1) {
            if (latestPoseEstimate.rawFiducials.length > 0) {
                double ambiguity = latestPoseEstimate.rawFiducials[0].ambiguity;
                if (ambiguity > MAX_POSE_AMBIGUITY) {
                    return false;
                }
            }
        }
        
        return true;
    }
    
    /**
     * Gets the standard deviations to use for the current pose estimate.
     * Multi-tag estimates get lower standard deviations (more trust).
     * 
     * @return Standard deviation matrix for pose estimation
     */
    public Matrix<N3, N1> getPoseEstimateStdDevs() {
        if (latestPoseEstimate == null || latestPoseEstimate.tagCount < MIN_TAG_COUNT) {
            return SINGLE_TAG_STD_DEVS;
        }
        return MULTI_TAG_STD_DEVS;
    }
    
    /**
     * Gets the current distance measurement from the LaserCAN in meters.
     * Returns the last valid measurement.
     * 
     * @return Distance in meters
     */
    public double getDistance() {
        return lastValidDistance;
    }
    
    /**
     * Checks if the LaserCAN distance measurement is currently valid.
     * Measurements older than MEASUREMENT_TIMEOUT are considered invalid.
     * 
     * @return true if distance measurement is valid and recent
     */
    public boolean isDistanceValid() {
        return (Timer.getFPGATimestamp() - lastMeasurementTime) < MEASUREMENT_TIMEOUT;
    }
    
    /**
     * Checks if the Limelight currently has a valid target.
     * 
     * @return true if valid target is detected
     */
    public boolean hasTarget() {
        return hasValidTarget;
    }
    
    /**
     * Gets the horizontal angle to the target in degrees.
     * 
     * @return TX value in degrees
     */
    public double getTX() {
        return LimelightHelpers.getTX(LIMELIGHT_NAME);
    }
    
    /**
     * Gets the vertical angle to the target in degrees.
     * 
     * @return TY value in degrees
     */
    public double getTY() {
        return LimelightHelpers.getTY(LIMELIGHT_NAME);
    }
    
    /**
     * Gets the target area as a percentage of the image.
     * 
     * @return Target area (0-100)
     */
    public double getTargetArea() {
        return LimelightHelpers.getTA(LIMELIGHT_NAME);
    }
    
    /**
     * Sets the Limelight's active pipeline.
     * 
     * @param pipelineIndex Pipeline index (0-9)
     */
    public void setPipeline(int pipelineIndex) {
        LimelightHelpers.setPipelineIndex(LIMELIGHT_NAME, pipelineIndex);
    }
    
    /**
     * Sets the priority AprilTag ID for tracking.
     * 
     * @param tagID AprilTag ID to prioritize
     */
    public void setPriorityTag(int tagID) {
        LimelightHelpers.setPriorityTagID(LIMELIGHT_NAME, tagID);
    }
    
    /**
     * Forces the Limelight LEDs on.
     */
    public void setLEDsOn() {
        LimelightHelpers.setLEDMode_ForceOn(LIMELIGHT_NAME);
    }
    
    /**
     * Forces the Limelight LEDs off.
     */
    public void setLEDsOff() {
        LimelightHelpers.setLEDMode_ForceOff(LIMELIGHT_NAME);
    }
    
    /**
     * Sets the Limelight LEDs to pipeline control.
     */
    public void setLEDsPipelineControl() {
        LimelightHelpers.setLEDMode_PipelineControl(LIMELIGHT_NAME);
    }
    
    /**
     * Gets all raw fiducial detections from the Limelight.
     * 
     * @return Array of RawFiducial objects
     */
    public LimelightHelpers.RawFiducial[] getRawFiducials() {
        return LimelightHelpers.getRawFiducials(LIMELIGHT_NAME);
    }
    
    /**
     * Gets the LaserCAN device for direct access if needed.
     * 
     * @return LaserCan device instance
     */
    public LaserCan getLaserCan() {
        return laserCan;
    }
    
    /**
     * Creates a command to automatically align to an AprilTag at a specified distance.
     * Uses PID control for both rotation and forward/backward movement.
     * 
     * @param targetDistance Desired distance from the tag in meters
     * @param maxSpeed Maximum speed multiplier (0.0 to 1.0)
     * @return Command that aligns to the target
     */
    public Command autoAlignToTag(double targetDistance, double maxSpeed) {
        return this.run(() -> {
            // This will be filled in by the drivetrain control
        }).withName("AutoAlign to Tag");
    }
    
    /**
     * Calculates the rotation speed needed to align with the target.
     * Returns 0 if no valid target.
     * 
     * @param maxAngularRate Maximum angular rate in radians/second
     * @return Rotation speed in radians/second
     */
    public double calculateAlignmentRotation(double maxAngularRate) {
        if (!hasValidTarget) {
            return 0.0;
        }
        
        double tx = getTX();
        double output = rotationController.calculate(tx, 0.0);
        
        // Clamp output to max angular rate
        return Math.max(-maxAngularRate, Math.min(maxAngularRate, output));
    }
    
    /**
     * Calculates the forward speed needed to reach target distance.
     * Returns 0 if no valid distance measurement.
     * 
     * @param targetDistance Desired distance in meters
     * @param maxSpeed Maximum speed in meters/second
     * @return Forward speed in meters/second
     */
    public double calculateAlignmentForward(double targetDistance, double maxSpeed) {
        if (!isDistanceValid()) {
            return 0.0;
        }
        
        double currentDistance = getDistance();
        double output = forwardController.calculate(currentDistance, targetDistance);
        
        // Clamp output to max speed
        return Math.max(-maxSpeed, Math.min(maxSpeed, output));
    }
    
    /**
     * Checks if the robot is aligned with the target at the desired distance.
     * 
     * @return true if both rotation and distance are at setpoint
     */
    public boolean isAligned() {
        return rotationController.atSetpoint() && forwardController.atSetpoint();
    }
    
    /**
     * Resets the PID controllers used for auto-alignment.
     */
    public void resetAlignmentControllers() {
        rotationController.reset();
        forwardController.reset();
    }
}