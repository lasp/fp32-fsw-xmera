"""
Module tests for regionsOfInterestPruneF32: the adapter between the FPGA messages and the algorithm.

The algorithm itself is covered by the C++ tests in this directory. These tests check what the
adapter adds and what downstream modules rely on:

    test_message_connection        both inputs link and regionsIdentifiedOutMsg is written
    test_unlinked_input_raises     reset() rejects a missing rowColSumInMsg or binGridInMsg
    test_invalid_config_raises     reset() rejects centralPoint, alphaAreaPruneScaling, distanceScale or distanceExponent
                                   out of range
    test_single_object_published   corner, size, numberOfPixels, intensity and timeTag of one published region
    test_at_most_two_published     no more than the algorithm's 2 candidates are published
    test_highest_cost_region_first regions are published highest cost first, not closest first
    test_bypass_closest_region_first with the cost function bypassed, the region closest to centralPoint is first
    test_reconfigure               reconfigure() applies a new reference point without a reset
    test_bin_grid_mismatch         a bin grid that does not cover the image publishes no regions
    test_pixel_count_from_spans    numberOfPixels comes from the row/col spans, not the tile counts

The input messages are written directly from Python (no fpgaImagePipeline), so the tests control
exactly what the module sees: per-row/col counts and intensities and the per-tile lit counts.
"""

import numpy as np
import pytest

from xmera.architecture import messaging
from xmera.fp32 import regionsOfInterestPruneF32 as regionsOfInterestPrune
from xmera.utilities import SimulationBaseClass, macros

MAX_ROWS = 3000  # FPGA_ROW_COL_MAX_ROWS
MAX_COLS = 4096  # FPGA_ROW_COL_MAX_COLS
MAX_TILES = 3008  # FPGA_BIN_GRID_MAX_REGIONS
MAX_NUMBER_REGIONS = messaging.MAX_NUMBER_REGIONS
CANDIDATES_OUT_MAX = 2  # ROI_CANDIDATES_OUT_MAX in regionsOfInterestPruneAlgorithm.h

# Small test image: 200 x 300 px, 50 px tiles, reference point at its center.
NUM_ROWS = 200
NUM_COLS = 300
REGION_SIZE = 50
CENTRAL_POINT_X = NUM_COLS // 2
CENTRAL_POINT_Y = NUM_ROWS // 2

STEP_SEC = 1.0


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def make_frame(objects, num_rows=NUM_ROWS, num_cols=NUM_COLS, region_size=REGION_SIZE):
    """Build the two FPGA input payloads for an image holding rectangular objects.

    objects: list of (row, col, height, width, value); every pixel of an object is above threshold with
    blurred value `value`. Returns (rowColSumPayload, binGridPayload).
    """
    image = np.zeros((num_rows, num_cols), dtype=np.uint32)
    for row, col, height, width, value in objects:
        image[row:row + height, col:col + width] = value
    lit = image > 0

    row_col = messaging.FpgaRowColSumMsgF32Payload()
    row_col.numRows = num_rows
    row_col.numCols = num_cols
    row_col.rowSums = _padded(lit.sum(axis=1), MAX_ROWS)
    row_col.colSums = _padded(lit.sum(axis=0), MAX_COLS)
    row_col.rowIntensities = _padded(image.sum(axis=1), MAX_ROWS)
    row_col.colIntensities = _padded(image.sum(axis=0), MAX_COLS)

    tile_rows = -(-num_rows // region_size)
    tile_cols = -(-num_cols // region_size)
    tiles = []
    for tile_row in range(tile_rows):
        for tile_col in range(tile_cols):
            tile = messaging.FpgaBinRegionF32()
            tile.x = tile_col * region_size
            tile.y = tile_row * region_size
            tile.litPixelCount = int(lit[tile.y:tile.y + region_size, tile.x:tile.x + region_size].sum())
            tiles.append(tile)
    bin_grid = messaging.FpgaBinGridMsgF32Payload()
    bin_grid.regionSize = region_size
    bin_grid.numRegionRows = tile_rows
    bin_grid.numRegionCols = tile_cols
    bin_grid.numRegions = len(tiles)
    bin_grid.regions = tiles + [messaging.FpgaBinRegionF32() for _ in range(MAX_TILES - len(tiles))]
    return row_col, bin_grid


def _padded(values, length):
    out = [0] * length
    out[:len(values)] = [int(v) for v in values]
    return out


def make_pruner(central_point_x=CENTRAL_POINT_X, central_point_y=CENTRAL_POINT_Y, alpha=0.0, bypass=False):
    pruner = regionsOfInterestPrune.RegionsOfInterestPrune()
    pruner.ModelTag = "regionsOfInterestPrune"
    pruner.centralPoint = [central_point_x, central_point_y]
    pruner.alphaAreaPruneScaling = alpha
    pruner.bypassCostFunction = bypass
    return pruner


def make_sim(pruner, frame, link_row_col=True, link_bin_grid=True):
    """Sim with the pruner fed by standalone messages carrying `frame`; returns (sim, recorder, messages).

    The messages are returned so they stay alive as long as the sim does.
    """
    row_col, bin_grid = frame
    row_col_msg = messaging.FpgaRowColSumMsgF32().write(row_col)
    bin_grid_msg = messaging.FpgaBinGridMsgF32().write(bin_grid)
    if link_row_col:
        pruner.rowColSumInMsg.subscribeTo(row_col_msg)
    if link_bin_grid:
        pruner.binGridInMsg.subscribeTo(bin_grid_msg)

    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("testProcess")
    process.addTask(sim.CreateNewTask("testTask", macros.sec2nano(STEP_SEC)))
    sim.AddModelToTask("testTask", pruner)
    recorder = pruner.regionsIdentifiedOutMsg.recorder()
    sim.AddModelToTask("testTask", recorder)
    return sim, recorder, (row_col_msg, bin_grid_msg)


def run(sim, steps=1):
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(STEP_SEC * (steps - 1)))
    sim.ExecuteSimulation()


def published(recorder, step=-1):
    """Regions published at `step` as dicts, rank 1 first."""
    return [
        {
            "cornerX": recorder.cornerX[step][k],
            "cornerY": recorder.cornerY[step][k],
            "width": recorder.width[step][k],
            "height": recorder.height[step][k],
            "numberOfPixels": recorder.numberOfPixels[step][k],
            "intensity": recorder.intensity[step][k],
            "timeTag": recorder.timeTag[step][k],
        }
        for k in range(recorder.numberOfRegions[step])
    ]


# ---------------------------------------------------------------------------
# Wiring and configuration
# ---------------------------------------------------------------------------


def test_message_connection():
    """Both inputs link, and regionsIdentifiedOutMsg is written on the first step."""
    pruner = make_pruner()
    sim, recorder, _msgs = make_sim(pruner, make_frame([(95, 145, 10, 10, 200)]))

    assert pruner.rowColSumInMsg.isLinked()
    assert pruner.binGridInMsg.isLinked()
    run(sim)
    assert len(recorder.numberOfRegions) == 1
    assert recorder.numberOfRegions[0] == 1


@pytest.mark.parametrize("missing", ["rowColSumInMsg", "binGridInMsg"])
def test_unlinked_input_raises(missing):
    """reset() names the input that is not connected."""
    pruner = make_pruner()
    sim, _recorder, _msgs = make_sim(pruner,
                                     make_frame([]),
                                     link_row_col=(missing != "rowColSumInMsg"),
                                     link_bin_grid=(missing != "binGridInMsg"))
    with pytest.raises(RuntimeError, match=missing):
        sim.InitializeSimulation()


@pytest.mark.parametrize("field, value, message", [
    ("centralPoint", [0.0, CENTRAL_POINT_Y], r"centralPoint\.x"),
    ("centralPoint", [CENTRAL_POINT_X, 0.0], r"centralPoint\.y"),
    ("centralPoint", [MAX_COLS, CENTRAL_POINT_Y], r"centralPoint\.x"),
    ("centralPoint", [CENTRAL_POINT_X, MAX_ROWS], r"centralPoint\.y"),
    ("centralPoint", [MAX_COLS + 0.5, CENTRAL_POINT_Y], r"centralPoint\.x"),
    ("centralPoint", [CENTRAL_POINT_X, MAX_ROWS + 0.5], r"centralPoint\.y"),
    ("centralPoint", [-0.5, CENTRAL_POINT_Y], r"centralPoint\.x"),
    ("centralPoint", [CENTRAL_POINT_X, -0.5], r"centralPoint\.y"),
    ("centralPoint", [float("nan"), CENTRAL_POINT_Y], r"centralPoint\.x"),
    ("centralPoint", [CENTRAL_POINT_X, float("nan")], r"centralPoint\.y"),
    ("alphaAreaPruneScaling", 5.0, "alphaAreaPruneScaling"),
    ("alphaAreaPruneScaling", 1.5, "alphaAreaPruneScaling"),
    ("alphaAreaPruneScaling", -1.5, "alphaAreaPruneScaling"),
    ("alphaAreaPruneScaling", -2.0, "alphaAreaPruneScaling"),
    ("alphaAreaPruneScaling", float("inf"), "alphaAreaPruneScaling"),
    ("alphaAreaPruneScaling", float("-inf"), "alphaAreaPruneScaling"),
    ("alphaAreaPruneScaling", float("nan"), "alphaAreaPruneScaling"),
    ("distanceScale", 0.0, "distanceScale"),
    ("distanceScale", -1.0, "distanceScale"),
    ("distanceScale", float("inf"), "distanceScale"),
    ("distanceScale", float("nan"), "distanceScale"),
    ("distanceExponent", -0.1, "distanceExponent"),
    ("distanceExponent", 5.1, "distanceExponent"),
    ("distanceExponent", float("inf"), "distanceExponent"),
    ("distanceExponent", float("nan"), "distanceExponent"),
])
def test_invalid_config_raises(field, value, message):
    """reset() rejects a reference point on or outside the full image edges (NaN included), an alpha outside [-1, 1] or NaN
    (a negative alpha no longer bypasses the cost function: bypassCostFunction does), a distanceScale that is not above 0 and finite, or a distanceExponent
    outside [0, 5] or NaN."""
    pruner = make_pruner()
    setattr(pruner, field, value)
    sim, _recorder, _msgs = make_sim(pruner, make_frame([]))
    with pytest.raises(RuntimeError, match=message):
        sim.InitializeSimulation()


# ---------------------------------------------------------------------------
# Published regions
# ---------------------------------------------------------------------------


def test_single_object_published():
    """One object: the published region carries its top-left corner (cornerX = column,
    cornerY = row), its size, its 120 lit pixels (min of the row-span and col-span pixel counts),
    its intensity (10 x 12 pixels of value 200 = 24000, the min of the row-span and col-span sums)
    and the step time.
    """
    pruner = make_pruner()
    sim, recorder, _msgs = make_sim(pruner, make_frame([(95, 145, 10, 12, 200)]))
    run(sim, steps=2)

    regions = published(recorder)
    assert len(regions) == 1
    region = regions[0]
    assert (region["cornerX"], region["cornerY"]) == (145, 95)
    assert (region["width"], region["height"]) == (12, 10)
    assert region["numberOfPixels"] == 120
    assert region["intensity"] == 24000
    assert region["timeTag"] == pytest.approx(STEP_SEC)


def test_at_most_two_published():
    """Four objects in separate rows and cols give 4 boxes per pairing; the module publishes at most
    the algorithm's 2 candidates and leaves the remaining slots zero."""
    objects = [(20, 20, 10, 10, 200), (20, 250, 10, 10, 200), (160, 20, 10, 10, 200), (160, 250, 10, 10, 200)]
    pruner = make_pruner()
    sim, recorder, _msgs = make_sim(pruner, make_frame(objects))
    run(sim)

    assert recorder.numberOfRegions[0] == CANDIDATES_OUT_MAX
    for k in range(CANDIDATES_OUT_MAX, MAX_NUMBER_REGIONS):
        assert recorder.width[0][k] == 0 and recorder.height[0][k] == 0 and recorder.numberOfPixels[0][k] == 0
        assert recorder.intensity[0][k] == 0


def test_highest_cost_region_first():
    """Two objects on a diagonal: the brighter, larger one is published first although the other is closer
    to centralPoint (alpha = 0, so the cost is the plain intensity)."""
    near = (90, 160, 10, 10, 100)  # center (95, 165), 18 px from (100, 150), intensity 10 000
    far = (20, 20, 30, 30, 250)  # center (35, 35), intensity 225 000
    pruner = make_pruner()
    sim, recorder, _msgs = make_sim(pruner, make_frame([near, far]))
    run(sim)

    regions = published(recorder)
    assert len(regions) == 2
    assert (regions[0]["cornerX"], regions[0]["cornerY"]) == (20, 20)
    assert (regions[1]["cornerX"], regions[1]["cornerY"]) == (160, 90)


def test_bypass_closest_region_first():
    """Same scene with the cost function bypassed (bypassCostFunction = True): the region closer to centralPoint is
    published first, even though the other is brighter and larger."""
    near = (90, 160, 10, 10, 100)
    far = (20, 20, 30, 30, 250)
    pruner = make_pruner(bypass=True)
    sim, recorder, _msgs = make_sim(pruner, make_frame([near, far]))
    run(sim)

    regions = published(recorder)
    assert len(regions) == 2
    assert (regions[0]["cornerX"], regions[0]["cornerY"]) == (160, 90)
    assert (regions[1]["cornerX"], regions[1]["cornerY"]) == (20, 20)


def test_reconfigure():
    """reconfigure() pushes a new reference point into the running algorithm: moving centralPoint onto
    the far object makes it rank 1 on the next step. The cost function is bypassed so the ranking
    depends on the reference point alone."""
    near = (90, 160, 10, 10, 100)
    far = (20, 20, 30, 30, 250)
    pruner = make_pruner(bypass=True)
    sim, recorder, _msgs = make_sim(pruner, make_frame([near, far]))
    run(sim)
    assert (recorder.cornerX[0][0], recorder.cornerY[0][0]) == (160, 90)

    pruner.centralPoint = [35, 35]
    pruner.reconfigure()
    sim.ConfigureStopTime(macros.sec2nano(STEP_SEC))
    sim.ExecuteSimulation()
    assert (recorder.cornerX[-1][0], recorder.cornerY[-1][0]) == (20, 20)


def test_bin_grid_mismatch():
    """A bin grid whose tile layout does not cover the image cannot confirm any box, so nothing is
    published."""
    row_col, bin_grid = make_frame([(95, 145, 10, 10, 200)])
    bin_grid.numRegionRows += 1
    pruner = make_pruner()
    sim, recorder, _msgs = make_sim(pruner, (row_col, bin_grid))
    run(sim)

    assert recorder.numberOfRegions[0] == 0


def test_pixel_count_from_spans():
    """numberOfPixels is min(row-span pixels, col-span pixels): a huge lit count in the object's tile
    only confirms the box (Step 3) and does not change the published 120 pixels."""
    row_col, bin_grid = make_frame([(95, 145, 10, 12, 200)])
    tiles = list(bin_grid.regions)
    tile_index = (95 // REGION_SIZE) * (-(-NUM_COLS // REGION_SIZE)) + (145 // REGION_SIZE)
    tiles[tile_index].litPixelCount = 2**32 - 1
    bin_grid.regions = tiles
    pruner = make_pruner()
    sim, recorder, _msgs = make_sim(pruner, (row_col, bin_grid))
    run(sim)

    assert recorder.numberOfPixels[0][0] == 120
