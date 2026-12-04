from __future__ import annotations

from dataclasses import dataclass
import ctypes
import os
from pathlib import Path
import time

import numpy as np

from octos_object_perception.depth_geometry import CameraIntrinsics


@dataclass
class RgbdFrame:
    color_bgr: np.ndarray
    depth_m: np.ndarray
    intrinsics: CameraIntrinsics


def _wait_for_complete_frames(pipeline, timeout_ms: int, poll_timeout_ms: int = 300):
    import time

    deadline = time.monotonic() + timeout_ms / 1000.0
    while time.monotonic() < deadline:
        remaining_ms = max(1, int((deadline - time.monotonic()) * 1000))
        frames = pipeline.wait_for_frames(min(poll_timeout_ms, remaining_ms))
        if frames is None:
            continue
        if frames.get_color_frame() is not None and frames.get_depth_frame() is not None:
            return frames
    raise RuntimeError("Timed out waiting for complete Orbbec color+depth frames")


def _frame_data_array(frame, dtype) -> np.ndarray:
    raw = frame.get_data()
    if isinstance(raw, np.ndarray):
        data = np.ascontiguousarray(raw)
        if data.dtype == np.dtype(dtype):
            return data.reshape(-1)
        return data.view(dtype).reshape(-1)
    return np.frombuffer(raw, dtype=dtype)


def _color_frame_to_bgr(color_frame, obsdk) -> np.ndarray:
    import cv2

    width = color_frame.get_width()
    height = color_frame.get_height()
    fmt = color_frame.get_format()

    def sdk_convert(convert_format):
        converter = obsdk.FormatConvertFilter()
        converter.set_format_convert_format(convert_format)
        converted = converter.process(color_frame)
        if hasattr(converted, "as_video_frame"):
            converted = converted.as_video_frame()
        converted_width = getattr(converted, "get_width", lambda: width)()
        converted_height = getattr(converted, "get_height", lambda: height)()
        data = _frame_data_array(converted, np.uint8)
        return data.reshape((int(converted_height), int(converted_width), 3))

    if fmt == obsdk.OBFormat.MJPG:
        return sdk_convert(obsdk.OBConvertFormat.MJPG_TO_BGR888)
    if fmt == obsdk.OBFormat.RGB:
        data = _frame_data_array(color_frame, np.uint8)
        return cv2.cvtColor(data.reshape((height, width, 3)), cv2.COLOR_RGB2BGR)
    if fmt == obsdk.OBFormat.BGR:
        data = _frame_data_array(color_frame, np.uint8)
        # On Gemini335/SDK 1.10.16 the requested OB_FORMAT_BGR stream is backed
        # by YUYV and the Python frame buffer arrives in RGB channel order. Return
        # true OpenCV BGR for downstream cv2.imwrite / HSV logic.
        return cv2.cvtColor(data.reshape((height, width, 3)), cv2.COLOR_RGB2BGR)
    if fmt == obsdk.OBFormat.YUYV:
        rgb = sdk_convert(obsdk.OBConvertFormat.YUYV_TO_RGB888)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    raise RuntimeError(f"Unsupported Orbbec color frame format: {fmt}")


def _apply_output_color_fix(color_bgr: np.ndarray) -> np.ndarray:
    fix = os.environ.get("OCTOS_CAMERA_OUTPUT_COLOR_FIX", "").strip().lower()
    if not fix:
        return color_bgr
    if fix in {"swap_rb", "swap-rb"}:
        import cv2

        return cv2.cvtColor(color_bgr, cv2.COLOR_BGR2RGB)
    raise RuntimeError(f"Unsupported OCTOS_CAMERA_OUTPUT_COLOR_FIX: {fix}")


def _profile_intrinsics(profile):
    if hasattr(profile, "get_intrinsic"):
        return profile.get_intrinsic()
    return profile.get_intrinsics()


def _depth_frame_to_meters(depth_frame) -> np.ndarray:
    depth_raw = _frame_data_array(depth_frame, np.uint16).reshape(
        depth_frame.get_height(), depth_frame.get_width()
    )
    scale_to_millimeters = float(getattr(depth_frame, "get_depth_scale", lambda: 1.0)())
    return depth_raw.astype(np.float32) * scale_to_millimeters * 0.001


def _apply_enabled_depth_filters(depth_frame, filter_list):
    if filter_list is None:
        return depth_frame
    for index in range(filter_list.get_count()):
        post_filter = filter_list.get_filter(index)
        if post_filter and post_filter.is_enabled() and depth_frame is not None:
            filtered = post_filter.process(depth_frame)
            depth_frame = filtered.as_depth_frame()
    return depth_frame


def _video_profile(profile_list, width: int, height: int, fmt, fps: int):
    try:
        return profile_list.get_video_stream_profile(width, height, fmt, fps)
    except Exception:
        return profile_list.get_default_video_stream_profile()


class Gemini335Camera:
    """Minimal Orbbec Gemini 335 RGB-D capture wrapper.

    Importing this module does not import pyorbbecsdk. The native SDK is loaded
    only when opening or reading the camera.
    """

    def __init__(
        self,
        serial_number: str | None = None,
        *,
        color_size: tuple[int, int] | None = None,
        depth_size: tuple[int, int] = (848, 480),
        fps: int = 30,
        warmup_frames: int = 45,
    ) -> None:
        self.serial_number = serial_number
        self.warmup_frames = int(warmup_frames)
        if color_size is None:
            # Allow overriding the color resolution via env (e.g. "848x480") so
            # it can be matched to the hand-eye calibration without code edits.
            env = os.environ.get("OCTOS_CAMERA_COLOR_SIZE")
            if env and "x" in env.lower():
                w, h = env.lower().split("x", 1)
                color_size = (int(w), int(h))
            else:
                color_size = (1280, 720)
        self.color_size = (int(color_size[0]), int(color_size[1]))
        self.depth_size = (int(depth_size[0]), int(depth_size[1]))
        self.fps = int(fps)
        self._pipeline = None
        self._color_profile = None
        self._depth_profile = None
        self._depth_filter_list = None

    @staticmethod
    def _preload_sdk() -> None:
        candidates = [
            os.environ.get("ORBBEC_SDK_LIB"),
            "/home/dora/.local/lib/python3.10/site-packages/libOrbbecSDK.so.1.10",
            "/home/dora/SDK/pyorbbecsdk/install/lib/libOrbbecSDK.so.1.10",
            "/home/dora/SDK/pyorbbecsdk/sdk/lib/linux_x64/libOrbbecSDK.so.1.10",
            "/home/dora/SDK/OrbbecViewer_v1.10.22_202504110154_linux_x64_release/lib/libOrbbecSDK.so.1.10",
            "/home/dora/so101-sim/venv/lib/python3.10/site-packages/libOrbbecSDK.so.1.10",
        ]
        for candidate in candidates:
            if candidate and Path(candidate).is_file():
                ctypes.CDLL(str(candidate), mode=ctypes.RTLD_GLOBAL)
                return

    @classmethod
    def reboot_first_device(cls, wait_s: float = 8.0) -> None:
        cls._preload_sdk()
        import pyorbbecsdk as obsdk

        ctx = obsdk.Context()
        devices = ctx.query_devices()
        if devices.get_count() == 0:
            raise RuntimeError("No Orbbec Gemini device found")
        device = devices.get_device_by_index(0)
        device.reboot()
        time.sleep(max(0.0, float(wait_s)))

    def open(self) -> None:
        self._preload_sdk()
        import pyorbbecsdk as obsdk

        ctx = obsdk.Context()
        devices = ctx.query_devices()
        if devices.get_count() == 0:
            raise RuntimeError("No Orbbec Gemini device found")
        device = None
        if self.serial_number:
            device = devices.get_device_by_serial_number(self.serial_number)
        if device is None:
            device = devices.get_device_by_index(0)

        pipeline = obsdk.Pipeline(device)
        config = obsdk.Config()
        depth_profiles = pipeline.get_stream_profile_list(obsdk.OBSensorType.DEPTH_SENSOR)
        if depth_profiles is None:
            raise RuntimeError("Orbbec device has no depth sensor profile")
        depth_profile = _video_profile(
            depth_profiles,
            width=self.depth_size[0],
            height=self.depth_size[1],
            fmt=obsdk.OBFormat.Y16,
            fps=self.fps,
        )
        config.enable_stream(depth_profile)

        color_profiles = pipeline.get_stream_profile_list(obsdk.OBSensorType.COLOR_SENSOR)
        if color_profiles is None:
            raise RuntimeError("Orbbec device has no color sensor profile")
        color_format_name = os.environ.get("OCTOS_CAMERA_COLOR_FORMAT", "YUYV").upper()
        color_format = {
            "RGB": obsdk.OBFormat.RGB,
            "RGB888": obsdk.OBFormat.RGB,
            "YUYV": obsdk.OBFormat.YUYV,
            "BGR": obsdk.OBFormat.BGR,
            "MJPG": obsdk.OBFormat.MJPG,
        }.get(color_format_name)
        if color_format is None:
            raise RuntimeError(f"Unsupported OCTOS_CAMERA_COLOR_FORMAT: {color_format_name}")
        # Gemini335 on the 20T returns a constant gray image for RGB/RGB888
        # while YUYV produces a normal textured frame; keep the default on YUYV.
        color_profile = _video_profile(
            color_profiles,
            width=self.color_size[0],
            height=self.color_size[1],
            fmt=color_format,
            fps=self.fps,
        )
        config.enable_stream(color_profile)

        # Software depth-to-color alignment inside the pipeline. Hardware D2C
        # (HW_MODE) is unreliable on this unit (firmware accepts it but yields
        # no aligned frames), so we use SW_MODE. The aligned depth is resampled
        # to the color resolution, so the color intrinsics apply to both.
        config.set_align_mode(obsdk.OBAlignMode.SW_MODE)

        # Color exposure: MUST be set BEFORE pipeline.start — setting it while
        # streaming is silently ignored by the Gemini335 firmware, which left
        # the device on a stale manual value and produced overexposed frames.
        # Honor OCTOS_CAMERA_EXPOSURE (manual) when set; otherwise enable auto.
        # Failures are logged instead of swallowed so this never hides again.
        try:
            manual_exp = os.environ.get("OCTOS_CAMERA_EXPOSURE")
            if manual_exp:
                device.set_bool_property(obsdk.OBPropertyID.OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, False)
                device.set_int_property(obsdk.OBPropertyID.OB_PROP_COLOR_EXPOSURE_INT, int(manual_exp))
                print(f"[orbbec] manual exposure {manual_exp} set (pre-start)", flush=True)
            else:
                device.set_bool_property(obsdk.OBPropertyID.OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, True)
                print("[orbbec] auto exposure enabled (pre-start)", flush=True)
            # Gain: device default pins gain at 16 (max) which overexposes even
            # at tiny exposures (read back 2026-09-08: exposure=156 gain=16).
            # Pin gain low and let (auto) exposure compensate.
            manual_gain = os.environ.get("OCTOS_CAMERA_GAIN")
            if manual_gain:
                device.set_int_property(obsdk.OBPropertyID.OB_PROP_COLOR_GAIN_INT, int(manual_gain))
                print(f"[orbbec] manual gain {manual_gain} set (pre-start)", flush=True)
        except Exception as exc:  # noqa: BLE001 - log, don't hide
            print(f"[orbbec] exposure/gain setup failed: {exc}", flush=True)

        pipeline.start(config)
        try:
            pipeline.enable_frame_sync()
        except Exception:
            pass
        try:
            depth_sensor = device.get_sensor(obsdk.OBSensorType.DEPTH_SENSOR)
            self._depth_filter_list = depth_sensor.get_recommended_filters()
        except Exception:
            self._depth_filter_list = None
        # Warm up: drop the first frames so color auto-exposure / white balance
        # converge before the first read. Without this the initial frames are
        # badly underexposed and color detection (HSV masks) finds nothing.
        for _ in range(self.warmup_frames):
            try:
                if pipeline.wait_for_frames(200) is None:
                    continue
            except Exception:
                break
        self._pipeline = pipeline
        self._color_profile = color_profile
        self._depth_profile = depth_profile

    def close(self) -> None:
        if self._pipeline is not None:
            self._pipeline.stop()
        self._pipeline = None
        self._color_profile = None
        self._depth_profile = None
        self._depth_filter_list = None

    def read(self, timeout_ms: int = 3000) -> RgbdFrame:
        self._preload_sdk()
        import pyorbbecsdk as obsdk

        if self._pipeline is None:
            self.open()
        # Frames are already depth-to-color aligned by the pipeline (SW_MODE).
        frames = _wait_for_complete_frames(self._pipeline, timeout_ms)
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        if color_frame is None or depth_frame is None:
            raise RuntimeError("Aligned Orbbec frames missing color or depth frame")
        depth_frame = _apply_enabled_depth_filters(depth_frame, self._depth_filter_list)
        color_bgr = _apply_output_color_fix(_color_frame_to_bgr(color_frame, obsdk))
        depth_m = _depth_frame_to_meters(depth_frame)

        intr = _profile_intrinsics(self._color_profile)
        return RgbdFrame(
            color_bgr=color_bgr,
            depth_m=depth_m,
            intrinsics=CameraIntrinsics(
                fx=float(intr.fx),
                fy=float(intr.fy),
                cx=float(intr.cx),
                cy=float(intr.cy),
                width=int(color_frame.get_width()),
                height=int(color_frame.get_height()),
            ),
        )
