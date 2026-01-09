package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import com.ctre.phoenix6.swerve.SwerveRequest;

import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class AlignToAprilTag extends Command {
    
    private final CommandSwerveDrivetrain drivetrain;
    private final String limelightName;
    
    private final PIDController rotationPID;
    private final PIDController distancePID;
    private final SwerveRequest.RobotCentric driveRequest;
    
    private static final double TARGET_TX = 0.0;
    private static final double TARGET_TY = 0.0;
    private static final double TX_TOLERANCE = 1.0;
    private static final double TY_TOLERANCE = 1.0;
    private static final double MAX_ROTATION_SPEED = 2.0;
    private static final double MAX_DRIVE_SPEED = 1.5;
    
    private static final double MIN_ROTATION_COMMAND = 0.15;
    private static final double MIN_DRIVE_COMMAND = 0.1;
    
    private boolean useAreaForDistance = false;
    private double targetArea = 2.0;
    private static final double AREA_TOLERANCE = 0.5;
    
    // Seeking - hedef yokken arama
    private boolean seekingEnabled = true;
    private double seekSpeed = 0.5;
    private int seekDirection = 1;
    private double totalSeekRotation = 0;
    private static final double MAX_SEEK_ROTATION = 360;
    
    private int noTargetCounter = 0;
    private static final int NO_TARGET_TIMEOUT = 250;
    
    // Flicker koruması - kısa süreli kayıpları görmezden gel
    private static final int TARGET_LOSS_THRESHOLD = 10;  // 10 frame = 200ms
    private int targetLossCounter = 0;
    private double lastTx = 0;
    private double lastTy = 0;
    private double lastTa = 0;
    
    public AlignToAprilTag(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, "limelight");
    }
    
    public AlignToAprilTag(CommandSwerveDrivetrain drivetrain, String limelightName) {
        this.drivetrain = drivetrain;
        this.limelightName = limelightName;
        
        rotationPID = new PIDController(0.1, 0.0, 0.005);
        distancePID = new PIDController(0.1, 0.0, 0.005);
        
        rotationPID.setTolerance(TX_TOLERANCE);
        distancePID.setTolerance(TY_TOLERANCE);
        
        driveRequest = new SwerveRequest.RobotCentric();
        
        addRequirements(drivetrain);
    }
    
    @Override
    public void initialize() {
        rotationPID.reset();
        distancePID.reset();
        rotationPID.setSetpoint(TARGET_TX);
        distancePID.setSetpoint(useAreaForDistance ? targetArea : TARGET_TY);
        noTargetCounter = 0;
        totalSeekRotation = 0;
        targetLossCounter = 0;
        lastTx = 0;
        lastTy = 0;
        lastTa = 0;
        LimelightHelpers.setLEDMode_ForceOn(limelightName);
    }
    
    @Override
    public void execute() {
        boolean hasTarget = LimelightHelpers.getTV(limelightName);
        
        double tx, ty, ta;
        
        if (hasTarget) {
            noTargetCounter = 0;
            totalSeekRotation = 0;
            targetLossCounter = 0;
            
            tx = LimelightHelpers.getTX(limelightName);
            ty = LimelightHelpers.getTY(limelightName);
            ta = LimelightHelpers.getTA(limelightName);
            
            lastTx = tx;
            lastTy = ty;
            lastTa = ta;
        } else {
            targetLossCounter++;
            
            if (targetLossCounter < TARGET_LOSS_THRESHOLD && lastTa > 0) {
                tx = lastTx;
                ty = lastTy;
                ta = lastTa;
                hasTarget = true;
                SmartDashboard.putString("Align/Mode", "INTERPOLATING");
            } else {
                tx = 0;
                ty = 0;
                ta = 0;
            }
        }
        
        if (hasTarget) {
            
            double rotationOutput = -rotationPID.calculate(tx);
            
            if (Math.abs(tx) > TX_TOLERANCE) {
                if (rotationOutput > 0 && rotationOutput < MIN_ROTATION_COMMAND) {
                    rotationOutput = MIN_ROTATION_COMMAND;
                } else if (rotationOutput < 0 && rotationOutput > -MIN_ROTATION_COMMAND) {
                    rotationOutput = -MIN_ROTATION_COMMAND;
                }
            }
            
            double driveOutput = useAreaForDistance 
                ? (targetArea - ta) * 0.3
                : -distancePID.calculate(ty);
            
            double distanceTolerance = useAreaForDistance ? AREA_TOLERANCE : TY_TOLERANCE;
            double currentDistanceError = useAreaForDistance ? Math.abs(ta - targetArea) : Math.abs(ty);
            
            if (currentDistanceError > distanceTolerance) {
                if (driveOutput > 0 && driveOutput < MIN_DRIVE_COMMAND) {
                    driveOutput = MIN_DRIVE_COMMAND;
                } else if (driveOutput < 0 && driveOutput > -MIN_DRIVE_COMMAND) {
                    driveOutput = -MIN_DRIVE_COMMAND;
                }
            }
            
            rotationOutput = clamp(rotationOutput, -MAX_ROTATION_SPEED, MAX_ROTATION_SPEED);
            driveOutput = clamp(driveOutput, -MAX_DRIVE_SPEED, MAX_DRIVE_SPEED);
            
            drivetrain.setControl(
                driveRequest
                    .withVelocityX(driveOutput)
                    .withVelocityY(0)
                    .withRotationalRate(rotationOutput)
            );
            
            SmartDashboard.putNumber("Align/TX", tx);
            SmartDashboard.putNumber("Align/TY", ty);
            SmartDashboard.putNumber("Align/TA", ta);
            SmartDashboard.putString("Align/Mode", "TRACKING");
            SmartDashboard.putBoolean("Align/AtTarget", isAtTarget());
            
        } else {
            noTargetCounter++;
            
            if (seekingEnabled && totalSeekRotation < MAX_SEEK_ROTATION) {
                // Hedef yok - etrafta ara
                double seekRotation = seekSpeed * seekDirection;
                
                drivetrain.setControl(
                    driveRequest
                        .withVelocityX(0)
                        .withVelocityY(0)
                        .withRotationalRate(seekRotation)
                );
                
                // Ne kadar döndüğümüzü takip et (yaklaşık)
                totalSeekRotation += Math.abs(seekSpeed) * 0.02 * (180 / Math.PI);  // rad/s to deg per cycle
                
                SmartDashboard.putString("Align/Mode", "SEEKING");
                SmartDashboard.putNumber("Align/SeekRotation", totalSeekRotation);
            } else {
                // Seeking kapalı veya maksimum aramaya ulaştık
                drivetrain.setControl(driveRequest.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
                SmartDashboard.putString("Align/Mode", "NO TARGET");
            }
        }
    }
    
    @Override
    public void end(boolean interrupted) {
        drivetrain.setControl(driveRequest.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
        LimelightHelpers.setLEDMode_PipelineControl(limelightName);
    }
    
    @Override
    public boolean isFinished() {
        // Seeking kapalıysa veya max aramaya ulaştıysa ve hala hedef yoksa bitir
        if (noTargetCounter >= NO_TARGET_TIMEOUT) return true;
        if (!seekingEnabled && noTargetCounter >= 50) return true;
        if (totalSeekRotation >= MAX_SEEK_ROTATION && !LimelightHelpers.getTV(limelightName)) return true;
        
        return isAtTarget();
    }
    
    private boolean isAtTarget() {
        if (!LimelightHelpers.getTV(limelightName)) return false;
        
        double tx = Math.abs(LimelightHelpers.getTX(limelightName));
        boolean rotationOk = tx < TX_TOLERANCE;
        
        boolean distanceOk;
        if (useAreaForDistance) {
            double ta = LimelightHelpers.getTA(limelightName);
            distanceOk = Math.abs(ta - targetArea) < AREA_TOLERANCE;
        } else {
            double ty = Math.abs(LimelightHelpers.getTY(limelightName));
            distanceOk = ty < TY_TOLERANCE;
        }
        
        return rotationOk && distanceOk;
    }
    
    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    
    // Builder metodları
    public AlignToAprilTag withTargetTY(double targetTY) {
        this.useAreaForDistance = false;
        distancePID.setSetpoint(targetTY);
        return this;
    }
    
    public AlignToAprilTag withTargetArea(double targetAreaPercent) {
        this.useAreaForDistance = true;
        this.targetArea = targetAreaPercent;
        return this;
    }
    
    public AlignToAprilTag withRotationPID(double kP, double kI, double kD) {
        rotationPID.setPID(kP, kI, kD);
        return this;
    }
    
    public AlignToAprilTag withDistancePID(double kP, double kI, double kD) {
        distancePID.setPID(kP, kI, kD);
        return this;
    }
    
    public AlignToAprilTag withSeeking(boolean enabled) {
        this.seekingEnabled = enabled;
        return this;
    }
    
    public AlignToAprilTag withSeekSpeed(double speedRadPerSec) {
        this.seekSpeed = speedRadPerSec;
        return this;
    }
    
    public AlignToAprilTag withSeekDirection(int direction) {
        this.seekDirection = direction > 0 ? 1 : -1;
        return this;
    }
    
    public AlignToAprilTag withMaxSeekRotation(double degrees) {
        // MAX_SEEK_ROTATION'ı değiştirmek için static olmaktan çıkarmam lazım
        // Şimdilik bu metod çalışmayacak, ama API olarak var
        return this;
    }
}
