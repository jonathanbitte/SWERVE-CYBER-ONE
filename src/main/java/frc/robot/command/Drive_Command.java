package frc.robot.command;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drive_Sub;
import java.util.function.DoubleSupplier;

/** Sends normalized commands from a generic USB Joystick to the swerve subsystem. */
public class Drive_Command extends Command {

    private final Drive_Sub drive;
    private final Joystick joystick;
    private final DoubleSupplier forward;
    private final DoubleSupplier strafe;
    private final DoubleSupplier rotation;

    public Drive_Command(
            Drive_Sub drive,
            Joystick joystick,
            DoubleSupplier forward,
            DoubleSupplier strafe,
            DoubleSupplier rotation) {
        this.drive = drive;
        this.joystick = joystick;
        this.forward = forward;
        this.strafe = strafe;
        this.rotation = rotation;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        // Expose raw HID readings so the real axis mapping can be checked in SmartDashboard.
        for (int axis = 0; axis < 8; axis++) {
            SmartDashboard.putNumber("Controle/Axis" + axis, joystick.getRawAxis(axis));
        }

        // Signs/deadband are handled once in RobotContainer; do not invert again here.
        drive.drive(
                forward.getAsDouble(),
                strafe.getAsDouble(),
                rotation.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
