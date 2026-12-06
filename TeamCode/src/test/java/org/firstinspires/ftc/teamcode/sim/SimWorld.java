package org.firstinspires.ftc.teamcode.sim;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import java.util.List;

public interface SimWorld {
    void wire(OpMode opMode);

    long nanoTime();

    List<TelemetryPacket> packets();

    double nextLoopSeconds();

    void step(double dtSeconds);

    SimRecording.Tick.Builder tickAt(double seconds, String step, List<TelemetryPacket> packets);

    String madeOn();
}
