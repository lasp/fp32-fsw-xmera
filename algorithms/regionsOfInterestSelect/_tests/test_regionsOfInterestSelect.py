import matplotlib.pyplot as plt
import numpy as np
import pytest

from xmera.architecture import messaging
from xmera.fp32 import regionsOfInterestSelectF32
from xmera.utilities import SimulationBaseClass
from xmera.utilities import macros

pytestmark = pytest.mark.skipif(
    messaging.MAX_NUMBER_REGIONS < 3, reason="MAX_NUMBER_REGIONS is less than the 3 regions this test uses"
)

# Outputs are integer pixel values computed exactly, so all checks are exact.
# The input regions are top-left corner + size. The payload has no center-of-brightness fields; the adapter uses
# each region's center, cornerX/cornerY + width/height // 2.

@pytest.mark.parametrize('num_regions, use_windowing', [
    (1, False),
    (2, False),
    (3, False),
    (3, True),
])
def test_region_identification(show_plots, num_regions, use_windowing):
    """Test region identification with various configurations"""
    region_identification(show_plots, num_regions, use_windowing)


def test_config_properties():
    """Back-and-forth test that each attribute returns the value assigned to it."""
    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()

    # Max ROI separation (scalar)
    roi_module.maxRoiSeparation = 123
    np.testing.assert_equal(roi_module.maxRoiSeparation, 123,
                            err_msg="Max ROI separation attribute did not return the value set")

    # Window top-left corner (Eigen::Vector2i)
    roi_module.windowCorner = [256, 128]
    np.testing.assert_array_equal(np.array(roi_module.windowCorner).reshape([2]),
                                  [256, 128],
                                  err_msg="Window corner attribute did not return the value set")

    # Window size (width, height)
    roi_module.windowSize = [640, 480]
    np.testing.assert_array_equal(np.array(roi_module.windowSize).reshape([2]),
                                  [640, 480],
                                  err_msg="Window size attribute did not return the value set")

    # Image size (width, height)
    roi_module.imageSize = [1920, 1080]
    np.testing.assert_array_equal(np.array(roi_module.imageSize).reshape([2]),
                                  [1920, 1080],
                                  err_msg="Image size attribute did not return the value set")

    # Minimum detection size (scalar)
    roi_module.minimumDetectionSize = 7
    np.testing.assert_equal(roi_module.minimumDetectionSize, 7,
                            err_msg="Minimum detection size attribute did not return the value set")


def _make_module_sim(link_input=True):
    """Build a one-task sim holding the module, optionally with its input message linked."""
    sim = SimulationBaseClass.SimBaseClass()
    test_process = sim.CreateNewProcess("TestProcess")
    test_process.addTask(sim.CreateNewTask("unitTask", macros.sec2nano(0.1)))

    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()
    sim.AddModelToTask("unitTask", roi_module)
    regions_input_msg = None
    if link_input:
        regions_input_msg = messaging.RegionsIdentifiedMsgF32().write(messaging.RegionsIdentifiedMsgF32Payload())
        roi_module.roisInMsg.subscribeTo(regions_input_msg)
    # Return the message too so it stays alive for the lifetime of the sim
    return sim, roi_module, regions_input_msg


def test_reset_requires_input_message():
    """reset() rejects an unconnected roisInMsg."""
    sim, _, _ = _make_module_sim(link_input=False)
    with pytest.raises(RuntimeError, match="roisInMsg"):
        sim.InitializeSimulation()


@pytest.mark.parametrize("settings, message", [
    ({"maxRoiSeparation": 0}, "maxRoiSeparation"),
    ({"minimumDetectionSize": -1}, "minimumDetectionSize"),
    ({"imageSize": [0, 1024]}, "imageSize"),
    ({"windowCorner": [-1, 384]}, "windowCorner"),
    ({"windowSize": [-10, 10]}, "windowSize"),
    ({"windowCorner": [0, 0], "windowSize": [1200, 300]}, "window must lie inside the image"),
])
def test_reset_rejects_invalid_config(settings, message):
    """reset() rejects configuration properties the Config validation does not accept."""
    sim, roi_module, _input_msg = _make_module_sim()
    for name, value in settings.items():
        setattr(roi_module, name, value)
    with pytest.raises(RuntimeError, match=message):
        sim.InitializeSimulation()


def test_single_region_basic(show_plots):
    """Test with a single bright region"""
    task_name = "unitTask"
    process_name = "TestProcess"

    # Create simulation
    sim = SimulationBaseClass.SimBaseClass()
    test_process = sim.CreateNewProcess(process_name)
    test_process.addTask(sim.CreateNewTask(task_name, macros.sec2nano(0.1)))

    # Create module
    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()
    roi_module.modelTag = "roi_module"
    sim.AddModelToTask(task_name, roi_module)

    # Configure module
    roi_module.maxRoiSeparation = 100

    # Create input message with single region (slot 1; slots 0 and 2 are empty)
    regions_msg_payload = messaging.RegionsIdentifiedMsgF32Payload()
    regions_msg_payload.numberOfPixels      = [0,   250, 0]
    regions_msg_payload.cornerX             = [0,   502, 0]  # center 512
    regions_msg_payload.cornerY             = [0,   374, 0]  # center 384
    regions_msg_payload.width               = [0,    20, 0]
    regions_msg_payload.height              = [0,    20, 0]
    regions_msg_payload.timeTag             = [0.0, 0.0, 0.0]

    regions_input_msg = messaging.RegionsIdentifiedMsgF32().write(regions_msg_payload)
    roi_module.roisInMsg.subscribeTo(regions_input_msg)

    # Set up logging
    roi_log = roi_module.regionOutMsg.recorder()
    sim.AddModelToTask(task_name, roi_log)

    # Run simulation
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(1.0))
    sim.ExecuteSimulation()

    # Verify output
    output_pixels = roi_log.numberOfPixels[-1]
    output_corner_x = roi_log.cornerX[-1]
    output_corner_y = roi_log.cornerY[-1]

    # The output region is centered on 512, 384
    np.testing.assert_equal(output_pixels, 250, err_msg="Output pixel count incorrect")
    np.testing.assert_equal(output_corner_x, 512 - roi_log.width[-1] // 2, err_msg="Output corner X incorrect")
    np.testing.assert_equal(output_corner_y, 384 - roi_log.height[-1] // 2, err_msg="Output corner Y incorrect")


def test_zero_regions(show_plots):
    """Test with no detected regions"""
    task_name = "unitTask"
    process_name = "TestProcess"

    sim = SimulationBaseClass.SimBaseClass()
    test_process = sim.CreateNewProcess(process_name)
    test_process.addTask(sim.CreateNewTask(task_name, macros.sec2nano(0.1)))

    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()
    roi_module.modelTag = "roi_module"
    sim.AddModelToTask(task_name, roi_module)

    # Create empty input message
    regions_msg = messaging.RegionsIdentifiedMsgF32Payload()
    # All regions have zero pixels (default initialization)

    regions_input_msg = messaging.RegionsIdentifiedMsgF32().write(regions_msg)
    roi_module.roisInMsg.subscribeTo(regions_input_msg)

    roi_log = roi_module.regionOutMsg.recorder()
    sim.AddModelToTask(task_name, roi_log)

    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(1.0))
    sim.ExecuteSimulation()

    # Verify output is empty
    output_pixels = roi_log.numberOfPixels[-1]
    np.testing.assert_equal(output_pixels, 0, err_msg="Output should be empty with no input regions")


def test_region_merging(show_plots):
    """Test merging of close regions"""
    task_name = "unitTask"
    process_name = "TestProcess"

    sim = SimulationBaseClass.SimBaseClass()
    test_process = sim.CreateNewProcess(process_name)
    test_process.addTask(sim.CreateNewTask(task_name, macros.sec2nano(0.1)))

    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()
    roi_module.modelTag = "roi_module"
    sim.AddModelToTask(task_name, roi_module)

    # Set small separation to force merging
    roi_module.maxRoiSeparation = 50

    # Create two close regions
    regions_msg_payload = messaging.RegionsIdentifiedMsgF32Payload()
    regions_msg_payload.numberOfPixels      = [100, 80, 0]
    # Zero width and height, so each corner is also the region center
    regions_msg_payload.cornerX             = [500, 510, 0]
    regions_msg_payload.cornerY             = [400, 405, 0]

    regions_input_msg = messaging.RegionsIdentifiedMsgF32().write(regions_msg_payload)
    roi_module.roisInMsg.subscribeTo(regions_input_msg)

    roi_log = roi_module.regionOutMsg.recorder()
    sim.AddModelToTask(task_name, roi_log)

    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(1.0))
    sim.ExecuteSimulation()

    # Verify regions were merged (total pixel count = 180)
    output_pixels = roi_log.numberOfPixels[-1]
    np.testing.assert_equal(output_pixels, 180, err_msg="Regions should have been merged")

    # Verify center is the pixel-weighted barycenter (integer division, as in the algorithm)
    expected_center_x = (100 * 500 + 80 * 510) // 180
    expected_center_y = (100 * 400 + 80 * 405) // 180

    output_center_x = roi_log.centerOfBrightnessX[-1]
    output_center_y = roi_log.centerOfBrightnessY[-1]

    np.testing.assert_equal(output_center_x, expected_center_x, err_msg="Merged center X incorrect")
    np.testing.assert_equal(output_center_y, expected_center_y, err_msg="Merged center Y incorrect")


def test_windowing(show_plots):
    """Test windowing functionality"""
    task_name = "unitTask"
    process_name = "TestProcess"

    sim = SimulationBaseClass.SimBaseClass()
    test_process = sim.CreateNewProcess(process_name)
    test_process.addTask(sim.CreateNewTask(task_name, macros.sec2nano(0.1)))

    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()
    roi_module.modelTag = "roi_module"
    sim.AddModelToTask(task_name, roi_module)

    # Set up window with corner (312, 234) and size 400x300, centered at (512, 384)
    roi_module.windowCorner = [312, 234]
    roi_module.windowSize = [400, 300]

    # Create regions: one inside window, one outside
    regions_msg_payload = messaging.RegionsIdentifiedMsgF32Payload()
    regions_msg_payload.numberOfPixels      = [100, 200, 0]
    # Zero width and height, so each corner is also the region center
    regions_msg_payload.cornerX             = [500, 100, 0]
    regions_msg_payload.cornerY             = [380, 100, 0]

    regions_input_msg = messaging.RegionsIdentifiedMsgF32().write(regions_msg_payload)
    roi_module.roisInMsg.subscribeTo(regions_input_msg)

    roi_log = roi_module.regionOutMsg.recorder()
    sim.AddModelToTask(task_name, roi_log)

    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(1.0))
    sim.ExecuteSimulation()

    # Verify only the windowed region was detected
    output_pixels = roi_log.numberOfPixels[-1]
    output_center_x = roi_log.centerOfBrightnessX[-1]

    np.testing.assert_equal(output_pixels, 100, err_msg="Should only detect windowed region")
    np.testing.assert_equal(output_center_x, 500, err_msg="Should detect region inside window")


def region_identification(show_plots, num_regions, use_windowing):
    """Main test function for region identification"""

    task_name = "unitTask"
    process_name = "TestProcess"
    log_rate = 0.1

    # Create simulation
    sim = SimulationBaseClass.SimBaseClass()
    test_process = sim.CreateNewProcess(process_name)
    test_process.addTask(sim.CreateNewTask(task_name, macros.sec2nano(log_rate)))

    # Create module
    roi_module = regionsOfInterestSelectF32.RegionsOfInterestSelect()
    roi_module.modelTag = "roi_module"
    sim.AddModelToTask(task_name, roi_module)

    # Configure module parameters
    roi_module.maxRoiSeparation = 100

    if use_windowing:
        roi_module.windowCorner = [212, 184]  # centered at (512, 384)
        roi_module.windowSize = [600, 400]

    # Create input regions
    regions_msg_payload = messaging.RegionsIdentifiedMsgF32Payload()

    # Define test regions with varying properties
    # Ranked brightest first, as regionsOfInterestPrune publishes them
    test_regions = [
        {'pixels': 250, 'x': 512, 'y': 384},  # Center, brightest
        {'pixels': 150, 'x': 300, 'y': 300},
        {'pixels': 120, 'x': 700, 'y': 500},
        {'pixels': 80, 'x': 200, 'y': 600},
        {'pixels': 180, 'x': 600, 'y': 300},
    ]

    n = min(num_regions, len(test_regions))
    regions_msg_payload.numberOfPixels      = [test_regions[i]['pixels'] if i < n else 0   for i in range(3)]
    # The test regions give centers; the payload takes the top-left corner, center - size // 2
    size = 15
    regions_msg_payload.cornerX             = [test_regions[i]['x'] - size // 2 if i < n else 0 for i in range(3)]
    regions_msg_payload.cornerY             = [test_regions[i]['y'] - size // 2 if i < n else 0 for i in range(3)]
    regions_msg_payload.width               = [size                         if i < n else 0   for i in range(3)]
    regions_msg_payload.height              = [size                         if i < n else 0   for i in range(3)]
    regions_msg_payload.timeTag             = [i * 0.1                   if i < n else 0.0 for i in range(3)]
    regions_input_msg = messaging.RegionsIdentifiedMsgF32().write(regions_msg_payload)
    roi_module.roisInMsg.subscribeTo(regions_input_msg)

    # Set up logging
    roi_log = roi_module.regionOutMsg.recorder()
    sim.AddModelToTask(task_name, roi_log)

    # Run simulation
    sim_duration = 2.0
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(sim_duration))
    sim.ExecuteSimulation()

    # Extract results
    output_pixels = roi_log.numberOfPixels
    output_center_x = roi_log.centerOfBrightnessX
    output_center_y = roi_log.centerOfBrightnessY
    output_width = roi_log.width
    output_height = roi_log.height

    # Verify results
    if num_regions > 0:
        # Should have detected something
        assert output_pixels[-1] > 0, "Should have detected regions"

        if use_windowing:
            # With windowing, should prefer the centered region
            np.testing.assert_equal(output_center_x[-1], 512, err_msg="Windowing should prefer centered region")
        else:
            regions = test_regions[:num_regions]
            max_pixels = max(regions, key=lambda x: x['pixels'])["pixels"]
            # Without windowing, should select brightest (250 pixels at 512, 384)
            np.testing.assert_equal(output_pixels[-1], max_pixels, err_msg="Should select brightest region")

    # Plotting
    if show_plots:
        plt.close("all")

        # Plot detected region properties over time
        plt.figure(1, figsize=(12, 8))

        plt.subplot(2, 2, 1)
        plt.plot(roi_log.times() * macros.NANO2SEC, output_pixels, 'b-', linewidth=2)
        plt.xlabel('Time [s]')
        plt.ylabel('Pixel Count')
        plt.title('Detected Region Pixel Count')
        plt.grid(True)

        plt.subplot(2, 2, 2)
        plt.plot(roi_log.times() * macros.NANO2SEC, output_center_x, 'r-', linewidth=2, label='X')
        plt.plot(roi_log.times() * macros.NANO2SEC, output_center_y, 'g-', linewidth=2, label='Y')
        plt.xlabel('Time [s]')
        plt.ylabel('Position [pixels]')
        plt.title('Center of Brightness Position')
        plt.legend()
        plt.grid(True)

        plt.subplot(2, 2, 3)
        plt.plot(roi_log.times() * macros.NANO2SEC, output_width, 'b-', linewidth=2, label='Width')
        plt.plot(roi_log.times() * macros.NANO2SEC, output_height, 'r-', linewidth=2, label='Height')
        plt.xlabel('Time [s]')
        plt.ylabel('Size [pixels]')
        plt.title('Region Size')
        plt.legend()
        plt.grid(True)

        plt.subplot(2, 2, 4)
        # Visualize the regions on a 2D plot
        for i in range(min(num_regions, len(test_regions))):
            plt.scatter(test_regions[i]['x'], test_regions[i]['y'],
                       s=test_regions[i]['pixels'], alpha=0.5,
                       label=f"Region {i+1}")

        plt.scatter(output_center_x[-1], output_center_y[-1],
                   s=200, c='red', marker='*', edgecolors='black', linewidths=2,
                   label='Identified ROI', zorder=10)

        if use_windowing:
            rect_x, rect_y = 212, 184
            window_width = 600
            window_height = 400
            from matplotlib.patches import Rectangle
            rect = Rectangle((rect_x, rect_y), window_width, window_height,
                           linewidth=2, edgecolor='blue', facecolor='none',
                           label='Window')
            plt.gca().add_patch(rect)

        plt.xlabel('X Position [pixels]')
        plt.ylabel('Y Position [pixels]')
        plt.title('Spatial Distribution of Regions')
        plt.legend()
        plt.grid(True)
        plt.axis('equal')

        plt.tight_layout()
        plt.show()
        plt.close('all')


if __name__ == "__main__":
    region_identification(True,
                         3,
                         False)
