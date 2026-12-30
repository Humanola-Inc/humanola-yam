from humanola import robo
from pyzed import sl

WIDTH = 1920
HEIGHT = 1080
FPS = 30
MIN_DEPTH_M = 0.3


class ZedReader:
    def __init__(self, cam, view, width: int):
        self.cam = cam
        self.view = view
        self.width = width
        self.mat = sl.Mat()

    def get_image(self) -> robo.ImageFrame:
        err = self.cam.grab()
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED grab failed: {err}")
        self.cam.retrieve_image(self.mat, self.view)
        raw = self.mat.get_data().tobytes()
        return robo.ImageFrame(raw=raw, width=self.width, height=HEIGHT).update_tp_us()

    def close_stream(self):
        self.cam.close()


class ZedCamera:
    def __init__(self, serial: int, stereo: bool, depth: bool = False):
        self.serial = serial
        self.stereo = stereo
        self.depth = depth
        self.width = WIDTH * 2 if stereo else WIDTH
        self.height = HEIGHT

    def open(self) -> ZedReader:
        if self.stereo:
            init, cam, view = sl.InitParameters(), sl.Camera(), sl.VIEW.SIDE_BY_SIDE
            init.depth_mode = sl.DEPTH_MODE.NEURAL_LIGHT if self.depth else sl.DEPTH_MODE.NONE
            init.coordinate_units = sl.UNIT.METER
            init.enable_right_side_measure = self.depth
            init.depth_minimum_distance = MIN_DEPTH_M
        else:
            init, cam, view = sl.InitParametersOne(), sl.CameraOne(), sl.VIEW.LEFT
        init.camera_resolution = sl.RESOLUTION.HD1080
        init.camera_fps = FPS
        init.set_from_serial_number(self.serial)
        err = cam.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED {self.serial} open failed: {err}")
        return ZedReader(cam, view, self.width)
