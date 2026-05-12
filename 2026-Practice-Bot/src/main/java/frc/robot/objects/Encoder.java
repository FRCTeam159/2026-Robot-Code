package frc.robot.objects;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.units.measure.Angle;

public class Encoder {
    CANcoder can_encoder;
    CANcoderConfiguration config = new CANcoderConfiguration();

    double offset = 0;

    /** creates can_encoder and configures it */
    public Encoder(int id) {
        
        can_encoder = new CANcoder(id);
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        can_encoder.getConfigurator().apply(config);
    }


    /** Sets offset and reconfigures the encoder */
    public void setOffset(double new_offset) {
        offset = new_offset;
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        config.MagnetSensor.MagnetOffset = -offset;
        can_encoder.getConfigurator().apply(config);
    }

    public double getPosition() {
        StatusSignal<Angle> val = can_encoder.getPosition(true);
        double pos = val.getValueAsDouble();
        return pos;
    }

    public double getAbsolutePosition() {
        StatusSignal<Angle> val = can_encoder.getAbsolutePosition(true);
        return val.getValueAsDouble() - offset;
    }

}
