import os

import cv2
import numpy as np
import pytest

from xmera.architecture import messaging
from xmera.utilities import SimulationBaseClass, macros

try:
    from xmera.fp32 import centerOfBrightnessF32
    HAS_COB = True
except ImportError:
    HAS_COB = False

pytestmark = pytest.mark.skipif(not HAS_COB, reason="centerOfBrightness not built — check OpenCV option")

PATH = os.path.dirname(os.path.abspath(__file__))
PROCESS_RATE = macros.sec2nano(0.5)
# The centroid sums are exact (int64), so only the float32 output rounds.
COB_RTOL = 1e-6


def get_image_size(image_path):
    """Return (width, height) of an image file."""
    height, width = cv2.imread(image_path).shape[:2]
    return width, height


def reference_cob(image_path, blur, pixel_threshold, roi_center, roi_size):
    """Threshold the image like the reader and average the bright pixel coordinates inside the ROI.

    Returns ([x, y], pixel_count).
    """
    gray = cv2.cvtColor(cv2.imread(image_path, cv2.IMREAD_COLOR), cv2.COLOR_BGR2GRAY)
    _, thresholded = cv2.threshold(cv2.blur(gray, (blur, blur)), float(pixel_threshold), 255, cv2.THRESH_BINARY)
    col_start = roi_center[0] - roi_size[0] // 2
    row_start = roi_center[1] - roi_size[1] // 2
    rows, cols = np.nonzero(thresholded)
    inside = ((cols >= col_start) & (cols < col_start + roi_size[0])
              & (rows >= row_start) & (rows < row_start + roi_size[1]))
    pixel_count = int(np.count_nonzero(inside))
    assert pixel_count > 0, "Reference ROI has no bright pixels"
    return [cols[inside].mean(), rows[inside].mean()], pixel_count


def setup_cob_sim(image_path, blur, pixel_threshold, roi_center, roi_size,
                  brightness_avg_points=1,
                  brightness_increase_threshold=0.0):
    """Create and configure a COB simulation.

    Returns (sim, module, data_log, diag_log, roi_msg).
    Caller must keep roi_msg reference alive for the simulation's lifetime.
    """
    reader = centerOfBrightnessF32.ImageReaderFromFile()
    reader.setBlurSize(blur)
    reader.setPixelThreshold(pixel_threshold)
    reader.setFileName(image_path)

    module = centerOfBrightnessF32.CenterOfBrightness(reader)
    module.modelTag = "cob_test"
    module.relativeBrightnessIncreaseThreshold = brightness_increase_threshold
    module.numberOfPointsBrightnessAverage = brightness_avg_points

    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("test_process")
    process.addTask(sim.CreateNewTask("test_task", PROCESS_RATE))
    sim.AddModelToTask("test_task", module)

    roi_msg_data = messaging.RegionOfInterestMsgF32Payload()
    roi_msg_data.centerX = roi_center[0]
    roi_msg_data.centerY = roi_center[1]
    roi_msg_data.width = roi_size[0]
    roi_msg_data.height = roi_size[1]
    roi_msg_data.timeTag = 1e9
    roi_msg = messaging.RegionOfInterestMsgF32().write(roi_msg_data)
    module.roiInMsg.subscribeTo(roi_msg)

    data_log = module.opnavCOBOutMsg.recorder()
    diag_log = module.centerOfBrightnessDiagnosticOutMsg.recorder()
    sim.AddModelToTask("test_task", data_log)
    sim.AddModelToTask("test_task", diag_log)

    return sim, module, data_log, diag_log, roi_msg


def run_cob_sim(stop_time=PROCESS_RATE, **setup_kwargs):
    """Set up and run a COB simulation. Returns (data_log, diag_log)."""
    sim, _, data_log, diag_log, _roi_msg = setup_cob_sim(**setup_kwargs)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(stop_time)
    sim.ExecuteSimulation()
    return data_log, diag_log


def assert_cob_matches_reference(image_path, blur, pixel_threshold, roi_center, roi_size):
    """Run the module on the first step and compare it with reference_cob."""
    data_log, diag_log = run_cob_sim(image_path=image_path, blur=blur, pixel_threshold=pixel_threshold,
                                     roi_center=roi_center, roi_size=roi_size)
    expected_cob, expected_pixels = reference_cob(image_path, blur, pixel_threshold, roi_center, roi_size)

    np.testing.assert_equal(data_log.valid[0], True)
    np.testing.assert_equal(diag_log.noPixelTrigger[0], False)
    np.testing.assert_equal(data_log.pixelsFound[0], expected_pixels)
    np.testing.assert_allclose(data_log.centerOfBrightness[0, :], expected_cob, rtol=COB_RTOL, atol=0,
                               err_msg="COB does not match the reference centroid")
    return data_log.centerOfBrightness[0, :]


def test_cob_circle():
    """full_circle.png with a full-image ROI: COB matches the reference and is near the image center."""
    image_path = os.path.join(PATH, "full_circle.png")
    width, height = get_image_size(image_path)

    cob = assert_cob_matches_reference(image_path, blur=1, pixel_threshold=50,
                                       roi_center=[width // 2, height // 2], roi_size=[width, height])

    np.testing.assert_allclose(cob, [width / 2, height / 2], atol=1.0,
                               err_msg="COB not near center for full_circle.png")


@pytest.mark.parametrize("roi_name", ["full", "inside_bright", "straddles_edge", "clipped_at_corner"])
def test_cob_windowed(roi_name):
    """half_half.png (right part bright): COB matches the reference for ROIs inside, across and outside the image."""
    image_path = os.path.join(PATH, "half_half.png")
    width, height = get_image_size(image_path)
    rois = {
        "full": ([width // 2, height // 2], [width, height]),
        "inside_bright": ([3 * width // 4, height // 2], [width // 4, height // 2]),
        "straddles_edge": ([width // 2, height // 2], [width // 2, height // 2]),
        "clipped_at_corner": ([width, height], [width // 2, height // 2]),
    }
    roi_center, roi_size = rois[roi_name]

    assert_cob_matches_reference(image_path, blur=1, pixel_threshold=50, roi_center=roi_center, roi_size=roi_size)


def test_threshold_impact():
    """threshold_test.png at threshold=50 vs 100: both match the reference, and the higher threshold shifts COB right."""
    image_path = os.path.join(PATH, "threshold_test.png")
    width, height = get_image_size(image_path)
    roi_center = [width // 2, height // 2]
    roi_size = [width, height]

    cob_50 = assert_cob_matches_reference(image_path, blur=1, pixel_threshold=50,
                                          roi_center=roi_center, roi_size=roi_size)
    cob_100 = assert_cob_matches_reference(image_path, blur=1, pixel_threshold=100,
                                           roi_center=roi_center, roi_size=roi_size)

    assert cob_100[0] > cob_50[0], "COB did not move right as threshold increased"


def test_cob_counts_origin_pixel(tmp_path):
    """A bright pixel at (0, 0) counts toward the COB."""
    image = np.zeros((6, 5, 3), dtype=np.uint8)
    image[0, 0] = 255  # row 0, column 0
    image[4, 2] = 255  # row 4, column 2
    image_path = str(tmp_path / "origin_pixel.png")
    cv2.imwrite(image_path, image)

    data_log, _ = run_cob_sim(image_path=image_path, blur=1, pixel_threshold=50,
                              roi_center=[2, 3], roi_size=[5, 6])

    np.testing.assert_equal(data_log.valid[0], True)
    np.testing.assert_equal(data_log.pixelsFound[0], 2)
    np.testing.assert_allclose(data_log.centerOfBrightness[0, :], [1.0, 2.0], rtol=0, atol=0)


def test_rolling_average():
    """ImageReaderFromFile.getCurrentImageTimeTag always returns 1, so only the first
    timestep is processed through the module. Rolling-average accumulation
    across multiple steps is verified at the C++ algorithm level (unit + fuzz
    tests). Here we confirm the single processed step sets the rolling average to
    its pixel count and subsequent steps are skipped."""
    image_path = os.path.join(PATH, "threshold_test.png")
    width, height = get_image_size(image_path)

    data_log, _ = run_cob_sim(stop_time=3 * PROCESS_RATE, image_path=image_path, blur=1, pixel_threshold=50,
                              roi_center=[width // 2, height // 2], roi_size=[width, height],
                              brightness_avg_points=3)

    brightness = data_log.rollingAverageBrightness.flatten()
    nonzero = brightness[brightness > 0]
    assert len(nonzero) == 1, (
        f"Expected exactly 1 nonzero brightness value (file reader is only fresh once), got {len(nonzero)}"
    )
    np.testing.assert_allclose(nonzero[0], data_log.pixelsFound[0], rtol=COB_RTOL,
                               err_msg="Rolling average of one step should equal its pixel count")


def test_diagnostics():
    """Diagnostic flags: noPixelTrigger and notExceedingBrightnessIncreaseTrigger."""
    image_path = os.path.join(PATH, "threshold_test.png")
    width, height = get_image_size(image_path)
    roi_center = [width // 2, height // 2]
    roi_size = [width, height]

    # threshold=255 -> no pixels more than threshold -> update sets noPixelTrigger
    data_np, diag_np = run_cob_sim(image_path=image_path, blur=1, pixel_threshold=255,
                                   roi_center=roi_center, roi_size=roi_size)
    np.testing.assert_equal(diag_np.noPixelTrigger[0], True)
    np.testing.assert_equal(diag_np.notExceedingBrightnessIncreaseTrigger[0], False)
    np.testing.assert_equal(data_np.valid[0], False)
    np.testing.assert_equal(data_np.pixelsFound[0], 0)

    # relativeBrightnessIncreaseThreshold=inf -> pixels found but brightness check fails
    data_bi, diag_bi = run_cob_sim(image_path=image_path, blur=1, pixel_threshold=50,
                                   roi_center=roi_center, roi_size=roi_size,
                                   brightness_increase_threshold=float('inf'))
    np.testing.assert_equal(diag_bi.noPixelTrigger[0], False)
    np.testing.assert_equal(diag_bi.notExceedingBrightnessIncreaseTrigger[0], True)
    np.testing.assert_equal(data_bi.valid[0], False)
    np.testing.assert_equal(data_bi.pixelsFound[0], 0)


def test_image_freshness_check():
    """ImageReaderFromFile.getCurrentImageTimeTag always returns 1, so only the first
    timestep processes the image (1 > previousImageTimeTag which starts at 0).
    Subsequent timesteps see 1 > 1 which is false, skipping the stale image."""
    image_path = os.path.join(PATH, "full_circle.png")
    width, height = get_image_size(image_path)
    roi_center = [width // 2, height // 2]
    roi_size = [width, height]

    data_log, _ = run_cob_sim(stop_time=3 * PROCESS_RATE, image_path=image_path, blur=1, pixel_threshold=50,
                              roi_center=roi_center, roi_size=roi_size)

    valid = data_log.valid.flatten()

    # Exactly one update should process the image
    assert np.sum(valid) == 1, f"Expected exactly 1 valid step, got {np.sum(valid)}"

    # That valid step should have the reference COB
    expected_cob, _ = reference_cob(image_path, 1, 50, roi_center, roi_size)
    np.testing.assert_allclose(data_log.centerOfBrightness[np.argmax(valid), :], expected_cob, rtol=COB_RTOL,
                               err_msg="COB does not match the reference on the valid step")


# ---------------------------------------------------------------------------
# ImageReaderFromMessage tests
# ---------------------------------------------------------------------------

def test_img_msg_setters_getters():
    """ImageReaderFromMessage setters/getters round-trip."""
    reader = centerOfBrightnessF32.ImageReaderFromMessage()
    reader.setBlurSize(7)
    assert reader.getBlurSize() == 7
    reader.setPixelThreshold(42.5)
    assert reader.getPixelThreshold() == 42.5


@pytest.mark.parametrize("valid, previous_time_tag, expected", [
    (1, 1000, 5000),  # newer than the previous image
    (1, 5000, 0),     # same as the previous image
    (1, 9000, 0),     # older than the previous image
    (0, 1000, 0),     # invalid image
])
def test_img_msg_check_for_new_image(valid, previous_time_tag, expected):
    """getCurrentImageTimeTag returns the [ns] timeTag of a valid, newer image and 0 otherwise."""
    reader = centerOfBrightnessF32.ImageReaderFromMessage()

    payload = messaging.CameraImageMsgF32Payload()
    payload.timeTag = 5000
    payload.valid = valid
    img_msg = messaging.CameraImageMsgF32().write(payload)
    reader.imageInMsg.subscribeTo(img_msg)

    assert reader.getCurrentImageTimeTag(previous_time_tag) == expected
