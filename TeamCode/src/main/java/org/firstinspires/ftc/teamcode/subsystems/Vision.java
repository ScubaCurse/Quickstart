package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public class Vision {
    private Camera camera;
    private AprilTagDetection aprilTagDetection;
    public Vision(HardwareMap hardwareMap) {
        camera = hardwareMap.get(Camera.class, "camera");
    }
}
