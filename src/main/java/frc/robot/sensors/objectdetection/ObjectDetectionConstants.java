package frc.robot.sensors.objectdetection;

enum PhotonCameraSourceMode {
  RUBIKPI, PHOTONSIM
}
public class ObjectDetectionConstants {
  public static final PhotonCameraSourceMode PHOTON_SIM_SOURCE = PhotonCameraSourceMode.RUBIKPI; // TODO Change back to Sim Source
  public static final double TIMESTAMP_MAXIMUM_MS = 500;
}
