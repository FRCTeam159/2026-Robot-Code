// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.List;
import java.util.Optional;

import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.trajectory.EventMarker;

public class DriveChoreo extends Command {
    Drivetrain m_drive;

    double time_extension;

    boolean shooting = false;

    boolean isFirstPath;

    double kP = 2.5;
    double kPr = 2.5;

    final PIDController x_PID_controller = new PIDController(kP, 0, 0);
    final PIDController y_PID_controller = new PIDController(kP, 0, 0);
    final PIDController r_PID_controller = new PIDController(kPr, 0, 0);

    final double horizontal_feedforward_coeff = 1 / 6.0;
    final double rotation_feedforward_coeff = 1 / 3.0;

    private String file_path;

    Optional<Trajectory<SwerveSample>> trajectory;

    List<EventMarker> events;

    private double previous_sample = -1.0;
    private double previous_rotation = 0.0;

    private Pose2d previous_pose = new Pose2d();

    private Timer m_timer = new Timer();

    /**
     * @param path File path in the src\main\deploy\choreo folder to source the
     *             trajectory from
     */
    public DriveChoreo(Drivetrain drive, String path, double extra_duration, boolean firstPath) {
        m_drive = drive;
        file_path = path;
        time_extension = extra_duration;

        isFirstPath = firstPath;

        addRequirements(drive);
    }

    /**
     * @param path File path in the src\main\deploy\choreo folder to source the
     *             trajectory from
     */
    public DriveChoreo(Drivetrain drive, String path, double extra_duration) {
        this(drive, path, extra_duration, false);
    }

    /**
     * @param path File path in the src\main\deploy\choreo folder to source the
     *             trajectory from
     */
    public DriveChoreo(Drivetrain drive, String path) {
        this(drive, path, 0.0, false);
    }

    @Override
    public void initialize() {
        // Loads trajectory for you without using auto factories
        trajectory = Choreo.loadTrajectory(file_path);

        // Used to trigger actions during paths
        events = trajectory.get().events();

        // Reset the position to the start of the choreo path if it is the first path in
        // the sequence
        previous_pose = isFirstPath ? trajectory.get().sampleAt(0, false).get().getPose() : m_drive.getPose();
        m_drive.resetOdometry(previous_pose);

        previous_rotation = previous_pose.getRotation().getDegrees();

        m_timer.reset();
        m_timer.start();
    }

    /**
     * Detects if an event triggered within the time between this frame and the last
     * and triggers it if it was.
     * Returns true if the event was triggered
     * 
     * @param event       Which even to process
     * @param sample_time The timestamp of the current sample
     */
    private boolean proccessEvents(EventMarker event, double sample_time) {
        if (previous_sample < event.timestamp && sample_time >= event.timestamp) {
            switch (event.event) {
                default:
                    break;
                case "A":
                    shooting = true;
                    break;
                case "B":
                    shooting = false;
                    break;
            }

            return true;
        }

        return false;
    }

    @Override
    public void execute() {
        double sample_time = m_timer.get();
        Optional<SwerveSample> sample = trajectory.get()
                .sampleAt(Math.min(sample_time, trajectory.get().getTotalTime()), false);

        Pose2d target_pose = sample.get().getPose();
        ChassisSpeeds target_speed = sample.get().getChassisSpeeds();

        // Processes every event and removes ones that were triggered
        events.removeIf((EventMarker event) -> proccessEvents(event, sample_time));

        previous_sample = sample_time;

        Pose2d current_pose = m_drive.getPose();

        double angle_diff = target_pose.getRotation().getDegrees() - previous_rotation;

        // Unwraps the angle when it passes 180 degrees
        double target_angle = previous_rotation + (angle_diff - 360 * Math.round(angle_diff / 360));
        previous_rotation = target_angle;
        target_angle *= Math.PI / 180;

        double vx = x_PID_controller.calculate(current_pose.getX(), target_pose.getX())
                + target_speed.vxMetersPerSecond * horizontal_feedforward_coeff;
        double vy = y_PID_controller.calculate(current_pose.getY(), target_pose.getY())
                + target_speed.vyMetersPerSecond * horizontal_feedforward_coeff;
        double vr = r_PID_controller.calculate(m_drive.getRotation2d().getRadians(), target_angle)
                + target_speed.omegaRadiansPerSecond * rotation_feedforward_coeff;

        m_drive.drive(vx, vy, vr, true);
    }

    @Override
    public boolean isFinished() {
        return m_timer.get() >= trajectory.get().getTotalTime() + time_extension;

        // This is code to stop the execution of the command if the robot has reached
        // the destination
        // It may not work :)

        // double time = m_timer.get();
        // double duration = trajectory.get().getTotalTime();

        // Pose2d current_pose = m_drive.getPose();
        // double delta_t = time - previous_is_finished_sample;

        // double delta_x = current_pose.getX() - previous_pose.getX();
        // double delta_y = current_pose.getY() - previous_pose.getY();
        // double delta_r = current_pose.getRotation().getDegrees() -
        // previous_pose.getRotation().getDegrees();

        // double x_velocity = delta_x / delta_t;
        // double y_velocity = delta_y / delta_t;
        // double r_velocity = delta_r / delta_t;

        // previous_is_finished_sample = time;
        // previous_pose = current_pose;

        // Optional<SwerveSample> sample =
        // trajectory.get().sampleAt(trajectory.get().getTotalTime(), false);
        // Pose2d target_pose = sample.get().getPose();

        // double diff_x = target_pose.getX() - current_pose.getX();
        // double diff_y = target_pose.getY() - current_pose.getY();
        // double diff_r = target_pose.getRotation().getDegrees() -
        // current_pose.getRotation().getDegrees();

        // //System.out.println(String.format("VX: %.2f, VY: %.2f, VR: %.2f",
        // x_velocity, y_velocity, r_velocity));
        // //System.out.println(String.format("X: %.2f, Y: %.2f, R: %.2f", diff_x,
        // diff_y, diff_r));

        // if (time >= duration + time_extension ){
        // System.out.println("Terminated choreo sequence: Out of time");
        // } else if(time >= duration &&
        // (Math.abs(x_velocity) < max_end_velocity_linear) &&
        // (Math.abs(y_velocity) < max_end_velocity_linear) &&
        // (Math.abs(r_velocity) < max_end_velocity_rotation) &&
        // (Math.abs(diff_x) < position_threshold) &&
        // (Math.abs(diff_y) < position_threshold) &&
        // (Math.abs(diff_r) < rotation_threshold)
        // ){
        // System.out.println("Terminated choreo sequence: At Target Position");
        // }

        // return (time >= duration + time_extension || (time >= duration &&
        // (Math.abs(x_velocity) < max_end_velocity_linear) &&
        // (Math.abs(y_velocity) < max_end_velocity_linear) &&
        // (Math.abs(r_velocity) < max_end_velocity_rotation) &&
        // (Math.abs(diff_x) < position_threshold) &&
        // (Math.abs(diff_y) < position_threshold) &&
        // (Math.abs(diff_r) < rotation_threshold)
        // ));
    }
}
