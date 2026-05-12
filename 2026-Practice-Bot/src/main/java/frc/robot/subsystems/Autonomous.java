package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.Wait;
import frc.robot.commands.DriveChoreo;
import frc.robot.commands.DrivePath;

public class Autonomous {
    Drivetrain m_drivetrain;

    enum AutoMode {
        CENTER,
        HUMAN,
        DEPOT,
        NEUTRAL_RIGHT,
        NEUTRAL_LEFT,
        TEST
    }

    static SendableChooser<AutoMode> m_autochooser = new SendableChooser<AutoMode>();
    double m_Target = 1;
    // distances are in meters

    public Autonomous(Drivetrain drivetrain) {
        m_drivetrain = drivetrain;

        m_autochooser.addOption("Center Full", AutoMode.CENTER);
        m_autochooser.addOption("Human Pickup", AutoMode.HUMAN);
        m_autochooser.addOption("Depot Pickup", AutoMode.DEPOT);
        m_autochooser.addOption("Neutral Right", AutoMode.NEUTRAL_RIGHT);
        m_autochooser.addOption("Neutral Left", AutoMode.NEUTRAL_LEFT);
        m_autochooser.addOption("Test", AutoMode.TEST);

        SmartDashboard.putData(m_autochooser);
    }

    public SequentialCommandGroup getCommand() {
        DrivePath.setEndAtTag(false);
        AutoMode automode = m_autochooser.getSelected();
        return getAutoSequence(automode);
    }

    private SequentialCommandGroup getAutoSequence(AutoMode automode) {
        switch (automode) {
            default:
                return null;
            case CENTER:
                return new SequentialCommandGroup(
                        new DriveChoreo(m_drivetrain, "Full_Path_1", 1, true),
                        new Wait(m_drivetrain, 3),
                        new DriveChoreo(m_drivetrain, "Full_Path_2", 1, false));
            case HUMAN:
                return new SequentialCommandGroup(
                        new DriveChoreo(m_drivetrain, "Human_1", 0.5, true),
                        new Wait(m_drivetrain, 3),
                        new DriveChoreo(m_drivetrain, "Human_2", 0.5, false));
            case DEPOT:
                return new SequentialCommandGroup(
                        new DriveChoreo(m_drivetrain, "Depot", 0.5, true),
                        new Wait(m_drivetrain, 0.02));
            case NEUTRAL_RIGHT:
                return new SequentialCommandGroup(
                        new DriveChoreo(m_drivetrain, "Neutral_Right_1", 0.5, true),
                        new DriveChoreo(m_drivetrain, "Neutral_Right_2", 0.5, false));
            case NEUTRAL_LEFT:
                return new SequentialCommandGroup(
                        new DriveChoreo(m_drivetrain, "Neutral_Left_1", 0.5, true),
                        new DriveChoreo(m_drivetrain, "Neutral_Left_2", 0.5, false));
            case TEST:
                return new SequentialCommandGroup(
                        new DriveChoreo(m_drivetrain, "Test", 2, true));
        }
    }

    public void endAuto() {

    }

    public void initAuto() {
        m_drivetrain.resetOdometry();
    }
}
