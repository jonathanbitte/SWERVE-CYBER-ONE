package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Four-module swerve drivetrain. Module/state order is FL, FR, BL, BR. */
public class Drive_Sub extends SubsystemBase {

    // -------------------- HARDWARE MAP --------------------
    // Keep these IDs only if they match the CAN IDs printed on your actual controllers.
    // Your original file explicitly marked FR, BL and BR as values to be confirmed.
    private static final int FL_DRIVE_ID = 1;
    private static final int FL_TURN_ID = 2;
    private static final int FL_ENCODER_DIO = 2;

    private static final int FR_DRIVE_ID = 4; // CONFIRM on robot
    private static final int FR_TURN_ID = 3;  // CONFIRM on robot
    private static final int FR_ENCODER_DIO = 3; // CONFIRM wiring

    private static final int BL_DRIVE_ID = 5; // CONFIRM on robot
    private static final int BL_TURN_ID = 6;  // CONFIRM on robot
    private static final int BL_ENCODER_DIO = 1; // CONFIRM wiring

    private static final int BR_DRIVE_ID = 8; // CONFIRM on robot
    private static final int BR_TURN_ID = 7;  // CONFIRM on robot
    private static final int BR_ENCODER_DIO = 0; // CONFIRM wiring

    private static final int PIGEON_ID = 9;

    // Absolute encoder readings when each wheel is physically pointing straight forward.
    // These are preserved from your submitted project; recalibrate if the wheels are not straight.
    private static final double FL_OFFSET_DEGREES = 320.15;
    private static final double FR_OFFSET_DEGREES = 166.63;
    private static final double BL_OFFSET_DEGREES = 228.83;
    private static final double BR_OFFSET_DEGREES = 80.80;

    // Drive inversion: starting pattern follows the common mirrored left/right arrangement.
    // Verify on blocks: all four wheels must roll toward the robot's front for a +forward command.
    private static final boolean FL_DRIVE_INVERTED = false;
    private static final boolean FR_DRIVE_INVERTED = true;
    private static final boolean BL_DRIVE_INVERTED = false;
    private static final boolean BR_DRIVE_INVERTED = true;

    // Do not infer steering inversion from Tempest: it uses a different motor/module implementation.
    // Set a module to true only if its steering motor moves opposite to the commanded correction.
    private static final boolean FL_TURN_INVERTED = false;
    private static final boolean FR_TURN_INVERTED = false;
    private static final boolean BL_TURN_INVERTED = false;
    private static final boolean BR_TURN_INVERTED = false;

    // Set true for a module only if its raw absolute angle decreases when the wheel is rotated CCW.
    private static final boolean FL_ENCODER_INVERTED = false;
    private static final boolean FR_ENCODER_INVERTED = false;
    private static final boolean BL_ENCODER_INVERTED = false;
    private static final boolean BR_ENCODER_INVERTED = false;

    // Slow mode for first tests. Increase only after validating steering and drive directions.
    private static final double SPEED_SCALE = 0.25;

    // Keep robot-oriented while commissioning. Field-relative requires correct gyro direction/zero.
    private static final boolean FIELD_RELATIVE = false;
    // -----------------------------------------------------

    private final Pigeon2 gyro = new Pigeon2(PIGEON_ID);

    // Distances between wheel centers (not overall bumper dimensions), in meters.
    private static final double TRACK_WIDTH = 0.40;
    private static final double WHEEL_BASE = 0.43;

    private static final double MAX_SPEED = SwerveModule.MAX_WHEEL_SPEED;
    private static final double MAX_ANGULAR_SPEED =
            MAX_SPEED / Math.hypot(WHEEL_BASE / 2.0, TRACK_WIDTH / 2.0);

    private final Translation2d frontLeftLocation =
            new Translation2d(WHEEL_BASE / 2.0, TRACK_WIDTH / 2.0);
    private final Translation2d frontRightLocation =
            new Translation2d(WHEEL_BASE / 2.0, -TRACK_WIDTH / 2.0);
    private final Translation2d backLeftLocation =
            new Translation2d(-WHEEL_BASE / 2.0, TRACK_WIDTH / 2.0);
    private final Translation2d backRightLocation =
            new Translation2d(-WHEEL_BASE / 2.0, -TRACK_WIDTH / 2.0);

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(
                    frontLeftLocation,
                    frontRightLocation,
                    backLeftLocation,
                    backRightLocation);

    private final SwerveModule frontLeft =
            new SwerveModule(FL_DRIVE_ID, FL_TURN_ID, FL_ENCODER_DIO,
                    FL_OFFSET_DEGREES, FL_DRIVE_INVERTED, FL_TURN_INVERTED, FL_ENCODER_INVERTED);
    private final SwerveModule frontRight =
            new SwerveModule(FR_DRIVE_ID, FR_TURN_ID, FR_ENCODER_DIO,
                    FR_OFFSET_DEGREES, FR_DRIVE_INVERTED, FR_TURN_INVERTED, FR_ENCODER_INVERTED);
    private final SwerveModule backLeft =
            new SwerveModule(BL_DRIVE_ID, BL_TURN_ID, BL_ENCODER_DIO,
                    BL_OFFSET_DEGREES, BL_DRIVE_INVERTED, BL_TURN_INVERTED, BL_ENCODER_INVERTED);
    private final SwerveModule backRight =
            new SwerveModule(BR_DRIVE_ID, BR_TURN_ID, BR_ENCODER_DIO,
                    BR_OFFSET_DEGREES, BR_DRIVE_INVERTED, BR_TURN_INVERTED, BR_ENCODER_INVERTED);

    /** Inputs are normalized: forward, left, and counter-clockwise are positive. */
    public void drive(double forward, double strafe, double rotation) {
        double xSpeed = forward * MAX_SPEED * SPEED_SCALE;
        double ySpeed = strafe * MAX_SPEED * SPEED_SCALE;
        double omega = rotation * MAX_ANGULAR_SPEED * SPEED_SCALE;

        ChassisSpeeds speeds = FIELD_RELATIVE
                ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, omega, getRotation2d())
                : new ChassisSpeeds(xSpeed, ySpeed, omega);

        // Discretization reduces translation/rotation skew at the 20 ms command loop rate.
        ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.020);
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(discreteSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(states, MAX_SPEED);

        // Do not reorder these calls: kinematics returns FL, FR, BL, BR.
        frontLeft.setDesiredState(states[0]);
        frontRight.setDesiredState(states[1]);
        backLeft.setDesiredState(states[2]);
        backRight.setDesiredState(states[3]);
    }

    public double getHeading() {
        return gyro.getYaw().getValueAsDouble();
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    public void zeroGyro() {
        gyro.setYaw(0);
    }

    public void stop() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Swerve/Heading", getHeading());
        publish("FL", frontLeft);
        publish("FR", frontRight);
        publish("BL", backLeft);
        publish("BR", backRight);
    }

    private void publish(String name, SwerveModule module) {
        SmartDashboard.putNumber("Swerve/" + name + " Cru", module.getRawDegrees());
        SmartDashboard.putNumber("Swerve/" + name + " Angle", module.getAngle().getDegrees());
        SmartDashboard.putBoolean("Swerve/" + name + " Encoder OK", module.isEncoderConnected());
        SmartDashboard.putNumber("Swerve/" + name + " Drive mps", module.getDriveVelocityMetersPerSecond());
    }
}
