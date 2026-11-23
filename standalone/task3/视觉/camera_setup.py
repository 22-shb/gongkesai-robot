"""Identical camera orientation and illumination for calibration and tracking."""
CAM_W, CAM_H = 320, 240
CAM_FPS = 25
CAM_HMIRROR = CAM_VFLIP = False
FILL_LIGHT_DUTY = 0
LOCK_WARMUP_FRAMES = 20
CAM_READ_TIMEOUT_MS = 200
LOCK_EXPOSURE = False  # Keep AE/AWB active as the arm changes its view of the bright field.


def configure_camera(cam, sdk):
    cam.hmirror(int(CAM_HMIRROR))
    cam.vflip(int(CAM_VFLIP))
    cam.exp_mode(sdk.camera.AeMode.Auto)
    cam.awb_mode(sdk.camera.AwbMode.Auto)


def open_light_off(sdk):
    result = sdk.pinmap.set_pin_function('B25', 'PWM6')
    if result != sdk.err.Err.ERR_NONE:
        raise RuntimeError('B25/PWM6 mapping failed; cannot establish identical light state')
    light = sdk.pwm.PWM(6, freq=100000, duty=0, enable=True)
    try:
        light.duty(FILL_LIGHT_DUTY)
    except BaseException:
        light.close()
        raise
    return light
