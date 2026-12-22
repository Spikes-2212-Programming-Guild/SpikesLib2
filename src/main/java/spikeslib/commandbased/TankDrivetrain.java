package spikeslib.commandbased;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.motorcontrol.MotorController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import spikeslib.motors.MotorControllerGroup;

import java.util.function.Supplier;

public class TankDrivetrain extends DashboardSubsystem {

    protected final MotorController leftController;
    protected final MotorController rightController;

    private final DifferentialDrive drive;

    public TankDrivetrain(String namespaceName, MotorController leftController, MotorController rightController) {
        super(namespaceName);
        this.leftController = leftController;
        this.rightController = rightController;
        rightController.setInverted(true);
        drive = new DifferentialDrive(leftController, rightController);
        drive.setSafetyEnabled(false);
    }

    public TankDrivetrain(String namespaceName, MotorController leftMaster, MotorController leftSlave,
                          MotorController rightMaster, MotorController rightSlave) {
        this(namespaceName, new MotorControllerGroup(leftMaster, leftSlave),
                new MotorControllerGroup(rightMaster, rightSlave));
    }

    public void tankDrive(double leftSpeed, double rightSpeed, boolean squareInputs) {
        drive.tankDrive(leftSpeed, rightSpeed, squareInputs);
    }

    public void arcadeDrive(double moveValue, double rotateValue, boolean squareInputs) {
        drive.arcadeDrive(moveValue, rotateValue, squareInputs);
    }

    public void curvatureDrive(double speed, double curvature) {
        drive.curvatureDrive(speed, curvature, true);
    }

    public void setLeft(double leftSpeed) {
        leftController.set(leftSpeed);
    }

    public void setRight(double rightSpeed) {
        rightController.set(rightSpeed);
    }

    public void stop() {
        leftController.stopMotor();
        rightController.stopMotor();
    }

    public void setMotorSafety(boolean enabled) {
        drive.setSafetyEnabled(enabled);
    }

    public Command tankDrive(Supplier<Double> leftSpeed, Supplier<Double> rightSpeed, boolean squareInputs) {
        return Commands.runEnd(() -> tankDrive(leftSpeed.get(), rightSpeed.get(), squareInputs), this::stop);
    }

    public Command arcadeDrive(Supplier<Double> moveValue, Supplier<Double> rotateValue, boolean squareInputs) {
        return Commands.runEnd(() -> arcadeDrive(moveValue.get(), rotateValue.get(), squareInputs), this::stop);
    }

    public Command curvatureDrive(Supplier<Double> speed, Supplier<Double> curvature) {
        return Commands.runEnd(() -> curvatureDrive(speed.get(), curvature.get()), this::stop);
    }
}
