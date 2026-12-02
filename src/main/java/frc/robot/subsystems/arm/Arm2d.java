package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.SHOULDER_TO_WRIST_LENGTH_M;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_VISUAL_LENGTH_M;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;

/** AdvantageKit/SmartDashboard 2D visualization of the shoulder and wrist. */
public class Arm2d {

    private final LoggedMechanism2d mech;
    private final LoggedMechanismRoot2d root;
    private final LoggedMechanismLigament2d shoulder;
    private final LoggedMechanismLigament2d wrist;
    private final String name;

    public Arm2d(String name, Color8Bit color) {
        this.name = name;

        // The shoulder pivot is placed with enough room for the arm to swing in
        // either direction. Dimensions are in meters, matching the arm length.
        mech = new LoggedMechanism2d(2.0, 2.0);
        root = mech.getRoot("ShoulderPivot", 0.75, 0.75);

        shoulder = root.append(new LoggedMechanismLigament2d(
                "ShoulderLink", SHOULDER_TO_WRIST_LENGTH_M, 0.0, 10.0, color));
        wrist = shoulder.append(new LoggedMechanismLigament2d(
                "WristEndEffector", WRIST_VISUAL_LENGTH_M, 0.0, 8.0, color));
    }

    /**
     * Set the displayed joint angles in radians. Wrist angle is relative to the
     * shoulder link, so the wrist ligament's absolute orientation is their sum.
     */
    public void setAngles(double shoulderAngle_rad, double wristAngle_rad) {
        shoulder.setAngle(Math.toDegrees(shoulderAngle_rad));
        wrist.setAngle(Math.toDegrees(wristAngle_rad));
    }

    public void periodic() {
        SmartDashboard.putData(name, mech);
        Logger.recordOutput(name, mech);
    }
}

