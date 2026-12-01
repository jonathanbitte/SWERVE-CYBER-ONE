package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DutyCycleEncoder;

/** Swerve module using a NEO/SPARK MAX for drive, a SPARK MAX for steering,
 * and an absolute duty-cycle encoder connected to the roboRIO DIO. */
public class SwerveModule {

    // These match the assumptions already documented in your submitted project:
    // 4-inch wheel, 7.5:1 drive reduction, NEO free speed 5676 RPM.
    // Change these if your actual module gearbox/wheel differs.
    private static final double DRIVE_GEAR_RATIO = 7.5;
    private static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(4.0);
    private static final double WHEEL_CIRCUMFERENCE_METERS = Math.PI * WHEEL_DIAMETER_METERS;
    private static final double NEO_FREE_SPEED_RPM = 5676.0;

    public static final double MAX_WHEEL_SPEED =
            (NEO_FREE_SPEED_RPM / DRIVE_GEAR_RATIO) * WHEEL_CIRCUMFERENCE_METERS / 60.0;

    // Starter values for velocity control. Feedforward is based on NEO free speed;
    // tune kP on blocks using measured RPM and commanded RPM before driving on the floor.
    private static final double DRIVE_VELOCITY_KP = 0.0001;
    private static final double DRIVE_VELOCITY_KI = 0.0;
    private static final double DRIVE_VELOCITY_KD = 0.0;
    private static final double DRIVE_VELOCITY_KV_VOLTS_PER_RPM = 12.0 / NEO_FREE_SPEED_RPM;

    // Steering PID uses degrees, matching the absolute encoder angle reported below.
    private static final double TURN_KP = 0.01;
    private static final double MAX_TURN_OUTPUT = 0.50;
    private static final double MIN_SPEED_MPS = 0.01;

    private final SparkMax driveMotor;
    private final SparkMax turnMotor;
    private final SparkClosedLoopController driveController;
    private final RelativeEncoder driveEncoder;
    private final DutyCycleEncoder absoluteEncoder;

    private final double encoderOffsetDegrees;
    private final boolean encoderInverted;
    private final PIDController turnPID = new PIDController(TURN_KP, 0.0, 0.0);

    public SwerveModule(
            int driveMotorID,
            int turnMotorID,
            int encoderPort,
            double encoderOffsetDegrees,
            boolean driveInverted,
            boolean turnInverted,
            boolean encoderInverted) {

        driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
        turnMotor = new SparkMax(turnMotorID, MotorType.kBrushless);
        driveController = driveMotor.getClosedLoopController();
        driveEncoder = driveMotor.getEncoder();
        absoluteEncoder = new DutyCycleEncoder(encoderPort);

        this.encoderOffsetDegrees = encoderOffsetDegrees;
        this.encoderInverted = encoderInverted;

        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig
                .inverted(driveInverted)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(50);
        driveConfig.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .p(DRIVE_VELOCITY_KP, ClosedLoopSlot.kSlot1)
                .i(DRIVE_VELOCITY_KI, ClosedLoopSlot.kSlot1)
                .d(DRIVE_VELOCITY_KD, ClosedLoopSlot.kSlot1)
                .outputRange(-1.0, 1.0, ClosedLoopSlot.kSlot1)
                .feedForward
                .kV(DRIVE_VELOCITY_KV_VOLTS_PER_RPM, ClosedLoopSlot.kSlot1);
        driveMotor.configure(
                driveConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        SparkMaxConfig turnConfig = new SparkMaxConfig();
        turnConfig
                .inverted(turnInverted)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(20);
        turnMotor.configure(
                turnConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        // -180 and +180 degrees describe the same heading; wrap the PID error.
        turnPID.enableContinuousInput(-180.0, 180.0);
    }

    public boolean isEncoderConnected() {
        return absoluteEncoder.isConnected();
    }

    /** Raw absolute encoder angle in degrees, before applying the module offset. */
    public double getRawDegrees() {
        double rotations = absoluteEncoder.get();
        if (encoderInverted) {
            rotations = 1.0 - rotations;
        }
        return rotations * 360.0;
    }

    /** Corrected module heading: 0 degrees means wheel points straight forward. */
    public Rotation2d getAngle() {
        double degrees = getRawDegrees() - encoderOffsetDegrees;
        return Rotation2d.fromDegrees(MathUtil.inputModulus(degrees, -180.0, 180.0));
    }

    public double getDriveVelocityMetersPerSecond() {
        double motorRpm = driveEncoder.getVelocity();
        double wheelRpm = motorRpm / DRIVE_GEAR_RATIO;
        return wheelRpm * WHEEL_CIRCUMFERENCE_METERS / 60.0;
    }

    public void setDesiredState(SwerveModuleState desiredState) {
        if (!isEncoderConnected()) {
            stop();
            return;
        }

        if (Math.abs(desiredState.speedMetersPerSecond) < MIN_SPEED_MPS) {
            driveMotor.stopMotor();
            turnMotor.stopMotor();
            return;
        }

        Rotation2d currentAngle = getAngle();

        // Same essential module logic as the Tempest code: optimize, then cosine compensation.
        desiredState.optimize(currentAngle);
        desiredState.cosineScale(currentAngle);

        // The SPARK's integrated NEO encoder reports motor RPM; convert wheel m/s to motor RPM.
        double wheelRpm =
                desiredState.speedMetersPerSecond / WHEEL_CIRCUMFERENCE_METERS * 60.0;
        double motorRpm = wheelRpm * DRIVE_GEAR_RATIO;
        driveController.setSetpoint(
                motorRpm,
                ControlType.kVelocity,
                ClosedLoopSlot.kSlot1);

        double turnOutput = turnPID.calculate(
                currentAngle.getDegrees(),
                desiredState.angle.getDegrees());
        turnMotor.set(MathUtil.clamp(turnOutput, -MAX_TURN_OUTPUT, MAX_TURN_OUTPUT));
    }

    public void stop() {
        driveMotor.stopMotor();
        turnMotor.stopMotor();
    }
}
