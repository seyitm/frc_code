package frc.robot.subsystems;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

public class VisionSubsystem extends SubsystemBase {
    
    private final CommandSwerveDrivetrain drivetrain;
    private final String limelightName;
    private boolean useMegaTag2 = true;
    
    private static final double MAX_POSE_AMBIGUITY = 0.2;
    private static final double MAX_POSE_DISTANCE = 4.0;
    private static final int MIN_TAG_COUNT = 1;
    
    // Angular velocity rejection - hızlı dönüşte vision'a güvenme
    private static final double MAX_ANGULAR_VELOCITY = 720;  // derece/saniye
    
    private double lastYaw = 0;
    private long lastTimestamp = 0;
    
    public VisionSubsystem(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, "limelight");
    }
    
    public VisionSubsystem(CommandSwerveDrivetrain drivetrain, String limelightName) {
        this.drivetrain = drivetrain;
        this.limelightName = limelightName;
    }
    
    @Override
    public void periodic() {
        Pose2d currentPose = drivetrain.getState().Pose;
        double currentYaw = currentPose.getRotation().getDegrees();
        long currentTime = System.currentTimeMillis();
        
        // Angular velocity hesapla
        double angularVelocity = 0;
        if (lastTimestamp > 0) {
            double dt = (currentTime - lastTimestamp) / 1000.0;
            if (dt > 0) {
                angularVelocity = Math.abs(currentYaw - lastYaw) / dt;
            }
        }
        lastYaw = currentYaw;
        lastTimestamp = currentTime;
        
        // MegaTag2 için robot yönünü gönder
        if (useMegaTag2) {
            LimelightHelpers.SetRobotOrientation(
                limelightName,
                currentYaw,
                0, 0, 0, 0, 0
            );
        }
        
        // Hızlı dönüşte vision'ı reddet
        if (angularVelocity > MAX_ANGULAR_VELOCITY) {
            SmartDashboard.putString("Vision/Status", "Rejected: Spinning");
            SmartDashboard.putNumber("Vision/AngularVel", angularVelocity);
            return;
        }
        
        PoseEstimate estimate = useMegaTag2 
            ? LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName)
            : LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName);
        
        if (isValidMeasurement(estimate)) {
            Matrix<N3, N1> stdDevs = calculateStdDevs(estimate);
            drivetrain.addVisionMeasurement(estimate.pose, estimate.timestampSeconds, stdDevs);
            
            SmartDashboard.putString("Vision/Status", "OK");
            SmartDashboard.putNumber("Vision/TagCount", estimate.tagCount);
            SmartDashboard.putNumber("Vision/AvgDist", estimate.avgTagDist);
        }
        
        SmartDashboard.putBoolean("Vision/HasTarget", LimelightHelpers.getTV(limelightName));
        SmartDashboard.putNumber("Vision/TX", LimelightHelpers.getTX(limelightName));
        SmartDashboard.putNumber("Vision/TY", LimelightHelpers.getTY(limelightName));
        SmartDashboard.putNumber("Vision/TA", LimelightHelpers.getTA(limelightName));
        SmartDashboard.putNumber("Vision/TagID", LimelightHelpers.getFiducialID(limelightName));
        SmartDashboard.putNumber("Vision/AngularVel", angularVelocity);
    }
    
    private boolean isValidMeasurement(PoseEstimate estimate) {
        if (estimate == null || estimate.tagCount < MIN_TAG_COUNT) return false;
        if (estimate.avgTagDist > MAX_POSE_DISTANCE) return false;
        if (estimate.pose.getX() == 0 && estimate.pose.getY() == 0) return false;
        
        double x = estimate.pose.getX();
        double y = estimate.pose.getY();
        if (x < -1 || x > 17 || y < -1 || y > 9) return false;
        
        if (estimate.tagCount == 1 && estimate.rawFiducials != null && estimate.rawFiducials.length > 0) {
            if (estimate.rawFiducials[0].ambiguity > MAX_POSE_AMBIGUITY) return false;
        }
        
        return true;
    }
    
    private Matrix<N3, N1> calculateStdDevs(PoseEstimate estimate) {
        double distance = estimate.avgTagDist;
        int tagCount = estimate.tagCount;
        
        double xyStdDev = 0.5 * (1.0 + distance * 0.3) * (tagCount > 1 ? 0.5 : 1.0);
        double rotStdDev = useMegaTag2 ? (xyStdDev * 2) : 9999;
        
        return VecBuilder.fill(xyStdDev, xyStdDev, rotStdDev);
    }
    
    public void setUseMegaTag2(boolean use) { this.useMegaTag2 = use; }
    public boolean hasTarget() { return LimelightHelpers.getTV(limelightName); }
    public double getTX() { return LimelightHelpers.getTX(limelightName); }
    public double getTY() { return LimelightHelpers.getTY(limelightName); }
    public double getTA() { return LimelightHelpers.getTA(limelightName); }
    public double getTagID() { return LimelightHelpers.getFiducialID(limelightName); }
    public void setPipeline(int index) { LimelightHelpers.setPipelineIndex(limelightName, index); }
    public void setPriorityTag(int tagId) { LimelightHelpers.setPriorityTagID(limelightName, tagId); }
}
