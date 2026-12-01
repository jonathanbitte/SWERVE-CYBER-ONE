package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.command.Drive_Command;
import frc.robot.subsystems.Drive_Sub;

/** Robot container for a generic USB gamepad (not an Xbox-specific HID). */
public class RobotContainer {

    // Change this only if the gamepad appears on a different USB port in Driver Station.
    private static final int DRIVER_USB_PORT = 0;

    // Generic HID axis mapping: common starting point for a two-stick USB gamepad.
    // Confirm the actual numbers in Driver Station > USB Devices > Axes.
    private static final int FORWARD_AXIS = 1;  // left stick vertical
    private static final int STRAFE_AXIS = 0;   // left stick horizontal
    private static final int ROTATION_AXIS = 2; // right stick horizontal

    // Sign conventions expected by Drive_Sub:
    // forward: stick pushed forward => positive
    // strafe:  stick pushed left    => positive
    // rotate:  right stick pushed left => positive (counter-clockwise)
    // These are starting values; adjust if Driver Station shows opposite signs.
    private static final double FORWARD_SIGN = -1.0;
    private static final double STRAFE_SIGN = -1.0;
    private static final double ROTATION_SIGN = -1.0;

    private static final double DEADBAND = 0.05;

    private final Joystick driver = new Joystick(DRIVER_USB_PORT);
    private final Drive_Sub drive = new Drive_Sub();

    public RobotContainer() {
        drive.setDefaultCommand(
                new Drive_Command(
                        drive,
                        driver,
                        () -> readAxis(FORWARD_AXIS, FORWARD_SIGN),
                        () -> readAxis(STRAFE_AXIS, STRAFE_SIGN),
                        () -> readAxis(ROTATION_AXIS, ROTATION_SIGN)));
    }

    private double readAxis(int axis, double sign) {
        return MathUtil.applyDeadband(driver.getRawAxis(axis) * sign, DEADBAND);
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
