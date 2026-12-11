.. raw:: latex

    {\LARGE \textbf{regionsOfInterestPrune}}
    \renewcommand{\arraystretch}{1.6}

Executive Summary
-----------------

This module finds the bounding boxes of the bright objects in one camera image. It does not read the image. It reads
the row and column sums that ``fpgaImagePipeline`` calculates from the image, and the bin grid of lit pixels per tile.
It then publishes a maximum of two boxes. The boxes are sorted by a cost function that uses the intensity and the area of
each box, a penalty for ghost boxes and, as an option, a penalty for the distance to a reference point
:math:`(x_0, y_0)`. The first box (R1) is the box with the highest cost.

The module is between the image pipeline and the region-of-interest selection::

    fpgaImagePipeline  ->  regionsOfInterestPrune  ->  ROI selection / centroiding

- **Input:** the row and column sums and intensities, and the bin grid of lit pixels per tile.
- **Output:** a maximum of two boxes, highest cost first.

Spans, Boxes and Ghost Boxes
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

- A **row sum** is the number of pixels above the threshold in one image row. A **column sum** is the same for one
  image column. The matching **intensities** are the sums of the pixel values above the threshold.
- A **span** is a run of adjacent rows (or columns) with a non-zero sum.
- A **box** is the crossing of one row span and one column span.
- A **ghost box** is a box that contains no object. Two objects that do not share rows or columns make two row spans
  and two column spans. Thus, the four crossings give the two real boxes and two ghost boxes. The module removes
  ghost boxes on unlit tiles with the bin grid. It does not remove the other ghost boxes, but it decreases their
  cost with a mismatch factor that it calculates from the projections.

Module Architecture
-------------------

The module has two layers:

- The **algorithm** (``regionsOfInterestPruneAlgorithm.h``/``.cpp``) has no framework dependencies. It keeps a
  validated ``RegionsOfInterestPruneConfig``. Its ``update()`` receives the row and column arrays and the bin grid of
  one image, and it gives a ``RoiCandidates`` list. An image larger than the full camera image (4096 x 3000) gives
  an empty list. ``update()`` does not cause an exception and does not allocate
  memory. The algorithm has no runtime state. Thus, the result of an update does not change the result of the next
  update.
- The **Xmera adapter** (``regionsOfInterestPrune.h``/``.cpp``) is a subclass of ``SysModel`` and does all of the
  messaging. At each update, it reads the two input messages, copies the lit pixel counts of the bin grid into one
  array, and calls the algorithm. It then writes the boxes to ``regionsIdentifiedOutMsg``. The adapter writes the
  output message at each update, also when there are no boxes.

The **Adamant adapter** is a C shim. It gives Ada FFI access to the algorithm through an opaque handle.

- The C functions are in ``regionsOfInterestPruneAlgorithm_c.h``/``.cpp``.
- The types at the boundary are in ``regionsOfInterestPruneTypes.h``.
- ``validateConfig()`` does not cause an exception. Ada uses it to make sure that a configuration is valid before
  it calls ``create()`` or ``setConfig()``, which cause an exception.
- The candidate array has 4 slots, because Step 2 can make 4 boxes. ``update()`` returns a maximum of 2 boxes in
  the first slots, and the other slots are zero. ``getMaxCandidatesCount()`` gives the number of slots (4), not the
  number of boxes.

Adapter Layer
-------------

The configuration uses a two-phase initialization. First, the caller sets the public properties. Then ``reset()``
makes sure that the two input messages are connected, makes the configuration, and makes the algorithm.

.. list-table:: Module I/O Messages
    :widths: 28 34 38
    :header-rows: 1

    * - Msg Variable Name
      - Msg Type
      - Description
    * - ``rowColSumInMsg``
      - :ref:`FpgaRowColSumMsgF32Payload`
      - Image size, and the lit pixel count and intensity of each row and each column.
    * - ``binGridInMsg``
      - :ref:`FpgaBinGridMsgF32Payload`
      - The image divided into square tiles, with the lit pixel count of each tile. It must cover the image of
        ``rowColSumInMsg``.
    * - ``regionsIdentifiedOutMsg``
      - :ref:`RegionsIdentifiedMsgF32Payload`
      - A maximum of two boxes, highest cost first.

Published Fields
~~~~~~~~~~~~~~~~

``numberOfRegions`` is the number of valid boxes (0, 1 or 2). For each box:

- ``cornerX`` is the first column and ``cornerY`` is the first row of the box.
- ``width`` and ``height`` are the size of the box in pixels.
- ``numberOfPixels`` is the lit pixel count of the box (Step 2).
- ``intensity`` is the estimated intensity of the box, :math:`I_\text{box}` (Step 2): the sum of the blurred pixel
  values above the threshold, as the smaller of the row-span and column-span sums. It is a ``float``, because the
  sum for a large box can be larger than the 32-bit integer range. It is exact up to :math:`2^{24}` (about 16.7
  million) and has about 7 significant digits above, the same precision as the cost in Step 4. Like
  ``numberOfPixels``, it can include light from outside the box (see Limitations).
- ``timeTag`` is the simulation time of the update, in seconds.

The entries after ``numberOfRegions`` are zero.

Configuration
~~~~~~~~~~~~~

``reset()`` validates the configuration parameters when it makes the algorithm configuration. A value that is not in
the valid range causes an ``fsw::invalid_argument`` exception, and the module does not make the algorithm.

.. list-table:: Configuration parameters
    :widths: 28 24 48
    :header-rows: 1

    * - Parameter
      - Valid range
      - Description
    * - ``centralPoint``
      - x: more than 0 and less than 4096 (``MAX_IMAGE_COLS``), y: more than 0 and less than 3000
        (``MAX_IMAGE_ROWS``)
      - Reference point ``[x, y]``: x is the column, y the row, as fractional positions on the pixel edges
        (see below). The image edges (0, 4096, 3000), positions outside the image, :math:`\pm\infty` and NaN
        are not valid. The default is ``[2048, 1500]``, the center of the full image.
    * - ``alphaAreaPruneScaling``
      - -1 to 1
      - [-] Effect of the box area on the cost: the area exponent of the cost is :math:`\alpha`. Values below
        -1, values above 1, :math:`\pm\infty` and NaN are not valid. The default is 0 (the area has no
        effect).
    * - ``distanceScale``
      - more than 0, finite
      - [px] The distance :math:`d_0` in the distance term of the cost. 0, negative values, :math:`\pm\infty`
        and NaN are not valid. The default is 50.
    * - ``distanceExponent``
      - 0 to 5 (``MAX_DISTANCE_EXPONENT``)
      - [-] The exponent :math:`g` of the distance term of the cost. 0 turns the distance term off. Negative
        values, values above 5, :math:`\pm\infty` and NaN are not valid. The default is 0.
    * - ``bypassCostFunction``
      - ``True`` or ``False``
      - [-] ``True`` bypasses the cost function: the boxes are sorted by the distance to ``centralPoint``
        only, and ``alphaAreaPruneScaling``, ``distanceScale`` and ``distanceExponent`` have no effect (they
        must still be valid). The default is ``False``.

``centralPoint`` and the published ``cornerX`` and ``cornerY`` are both in full-image pixels of the image in
``rowColSumInMsg``, but they count in different ways:

- ``cornerX`` and ``cornerY`` are **pixel numbers**: the first column and row of the box. They go from 0 to
  4095 and from 0 to 2999.
- ``centralPoint`` is a **position on the pixel edges**, like the marks on a ruler. Pixel :math:`p` covers the
  positions :math:`p` to :math:`p + 1`, so its center is at :math:`p + 0.5`. The image goes from 0 (the left
  or top edge) to 4096 or 3000 (the right or bottom edge). ``centralPoint`` can be any position strictly inside
  the image, fractions included; the edges themselves are not valid.

::

    pixel numbers:   [ 0 ][ 1 ][ 2 ][ 3 ] ... [4095]
    positions:       0    1    2    3    4 ... 4095   4096

``centralPoint`` uses positions because the algorithm only compares it with box centers, and a box center is
often between two pixels. A box with corner :math:`c` and width :math:`w` has its center at :math:`c + w/2`. For
example, a box over the columns 2 to 5 has its center at position 4, which is the line between pixel 3 and
pixel 4. The center of the full image is the position ``[2048, 1500]``, which is the default.

To put the reference point on the center of pixel :math:`(p_x, p_y)`, use
:math:`[p_x + 0.5, \; p_y + 0.5]`. ``[p_x, p_y]`` is the top-left corner of that pixel, half a pixel from its
center. This difference has an effect only when two boxes are at almost the same distance.

Two-Phase Initialization
~~~~~~~~~~~~~~~~~~~~~~~~

First, set the public configuration properties and connect the two input messages. Then ``reset()`` makes and
validates the configuration.

.. code-block:: python

    pruner = regionsOfInterestPruneF32.RegionsOfInterestPrune()
    pruner.centralPoint = [341, 250]     # [px] reference point [column, row]
    pruner.alphaAreaPruneScaling = 1.0   # [-] cost = intensity / area: prefer the denser box
    pruner.distanceScale = 50.0          # [px] d0 of the distance term
    pruner.distanceExponent = 2.0        # [-] g of the distance term: prefer boxes near centralPoint
    pruner.rowColSumInMsg.subscribeTo(pipeline.rowColSumOutMsg)
    pruner.binGridInMsg.subscribeTo(pipeline.binGridOutMsg)

    sim.AddModelToTask(task_name, pruner)
    sim.InitializeSimulation()
    sim.ExecuteSimulation()

    msg = pruner.regionsIdentifiedOutMsg.read()   # msg.cornerX[0], ... for R1

To give changed ``centralPoint``, ``alphaAreaPruneScaling``, ``distanceScale``, ``distanceExponent`` and
``bypassCostFunction`` values to a running algorithm, call ``reconfigure()``. The change has no effect until this call.

The adapter causes an exception in these cases:

- ``reset()`` causes an ``std::invalid_argument`` if ``rowColSumInMsg`` or ``binGridInMsg`` is not connected.
- ``updateState()`` and ``reconfigure()`` cause an ``XmeraLifecycleException`` if you call them before
  ``reset()``.

From Python, an invalid configuration has two different results:

- Through ``reset()`` (for example in ``InitializeSimulation()``), it causes a Python ``RuntimeError``.
- Through ``reconfigure()`` or ``RegionsOfInterestPruneConfig.create()`` called directly, it stops the Python
  process, because the module has no SWIG exception mapping. Before these calls, make sure that the values are
  valid with ``isValidCentralPointX()``, ``isValidCentralPointY()``, ``isValidAlphaAreaPruneScaling()``,
  ``isValidDistanceScale()`` and ``isValidDistanceExponent()``.

Detailed Module Description
---------------------------

The algorithm has six steps. In this section, :math:`(x_0, y_0)` is the reference point, :math:`x` is a column and
:math:`y` is a row.

Step 1: Find the Nearest Spans
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The algorithm scans ``rowSums`` one time from the start to the end. A span starts at a non-zero entry and stops at
the next zero entry. During the scan, the algorithm adds the entries of the span to get the lit pixel count of the
span, :math:`P`. It also adds the matching entries of ``rowIntensities`` to get the intensity of the span,
:math:`I`. The algorithm then does the same scan of ``colSums`` and ``colIntensities``.

The distance of a span is the distance from its midpoint to the reference coordinate:

.. math::

    d = \left| \, s + \tfrac{L}{2} - y_0 \, \right|

where :math:`s` is the first row of the span and :math:`L` is its length. For a column span, :math:`x_0` replaces
:math:`y_0`.

- The algorithm keeps only the ``ROW_SPANS_MAX`` (2) row spans and the ``COL_SPANS_MAX`` (2) column spans with the
  smallest distance.
- It keeps these spans in a small list that is sorted by distance. Thus, the algorithm does not keep all of the
  spans, and the memory does not change with the image size.
- If two spans have the same distance, the span with the larger intensity :math:`I` comes first. If the intensities
  are also equal, the span with more lit pixels :math:`P` comes first. If all three are equal, the earlier span
  comes first.

.. figure:: _Documentation/Figures/fig_step1_row_scan.png
    :width: 100%
    :align: center

    Step 1 on the row axis. One scan finds three spans, and each span adds its row counts (:math:`P`) and
    intensities (:math:`I`). The two spans with the midpoints nearest to :math:`y_0 = 6` (B, then A) are kept, and
    C is dropped.

Step 2: Make the Boxes
~~~~~~~~~~~~~~~~~~~~~~

Each kept row span crosses each kept column span. Each crossing is a box. Thus, there are a maximum of four boxes.

- The box starts at the first row of the row span and at the first column of the column span.
- Its height is the length of the row span, and its width is the length of the column span.
- The boxes are in this order: row span 0 with column span 0, row span 0 with column span 1, row span 1 with column
  span 0, row span 1 with column span 1. Row span 0 is the nearest row span.

The intensity of a box is

.. math::

    I_\text{box} = \min\left(I_\text{row span}, \; I_\text{col span}\right)

The row span also contains the light of the pixels outside the column span, and the column span also contains the
light outside the row span. Thus, :math:`I_\text{box}` is the smallest upper bound that the projections give. The
true intensity in the box can be smaller, but not larger.

The lit pixel count of a box (``litPixelCount``) is found in the same way:

.. math::

    P_\text{box} = \min\left(P_\text{row span}, \; P_\text{col span}\right)

It is exact for an object that does not share rows or columns with other lit pixels. It is not changed by other
objects in the same tile. The adapter publishes it as ``numberOfPixels``.

Mismatch Factor of the Ghost Boxes
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Two objects A and B that do not share rows or columns give two row spans and two column spans. Thus, the four
boxes are two real boxes and two ghost boxes::

    rows \ cols     col span 0    col span 1
    row span 0      box 0         box 1
    row span 1      box 2         box 3

    real boxes 0 and 3, ghost boxes 1 and 2   (or the opposite)

The row span and the column span of a real box contain the same object. Thus, their lit pixel counts are almost
equal, and their intensities are almost equal. A ghost box pairs the rows of one object with the columns of the
other object. The mismatch of a row span :math:`r` and a column span :math:`c` is

.. math::

    m(r, c) = \frac{|P_r - P_c|}{\max(P_r, P_c)} + \frac{|I_r - I_c|}{\max(I_r, I_c)}

Each fraction is zero when both values are zero. Each fraction is in :math:`[0, 1]` and has no unit, because the
difference is divided by the larger value. Thus, :math:`m` is in :math:`[0, 2]`, and it does not change when all of
the values are multiplied by the same number: a dim pair and a bright pair with the same ratio get the same
:math:`m`.

Each box gets the mismatch factor

.. math::

    M = 1 + m(r, c) \in [1, 3]

- :math:`M` is calculated only when there are two row spans and two column spans. With other numbers of spans, a
  ghost box cannot occur, and :math:`M = 1` for each box. (A span that contains two objects would also give a real
  box a large mismatch.)
- A real box has :math:`M` near 1. A ghost box has a larger :math:`M`.
- :math:`M` divides the cost in Step 4. Thus, a ghost box keeps between 1/3 and all of its cost. The algorithm does
  not remove a box because of :math:`M`.

.. figure:: _Documentation/Figures/roi_prune_step2b_ghosts.png
    :width: 100%
    :align: center

    Mismatch factor. Two objects give two row spans and two column spans, so the cross-product makes four boxes.
    The real boxes pair spans with the same pixel count and intensity (:math:`m = 0`, :math:`M = 1`). The ghost
    boxes pair the rows of one object with the columns of the other (:math:`m = 1.33`, :math:`M = 2.33`). With
    :math:`\alpha = 0`, the cost of each ghost box is :math:`40 / 2.33 \approx 17`, less than the cost of both real
    boxes (40 and 180). Inset: identical objects make each mismatch zero, so all four boxes get :math:`M = 1`.

Step 3: Remove the Boxes on Unlit Tiles
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The bin grid divides the image into square tiles of ``regionSize`` pixels. The tiles at the right and bottom edges
can be smaller.

- For each box, the algorithm looks at the lit pixel counts of the tiles that the box covers, and stops at the
  first tile that is lit.
- If no covered tile is lit (their sum is zero), the box is not on a lit pixel, and the algorithm removes it. A
  ghost box of two objects in different tiles is usually on unlit tiles. Thus, this step removes most of the ghost
  boxes.
- The tile counts are used only for this check. They include all of the pixels of each covered tile, also the
  pixels outside the box, so they do not give the lit pixel count of the box. The published ``numberOfPixels``
  comes from Step 2.

.. figure:: _Documentation/Figures/roi_prune_step3_lit_tiles.png
    :width: 100%
    :align: center

    Step 3. The bin grid has 3 x 3 tiles of 4 pixels, and the edge tiles are 2 pixels wide. Step 2 made four
    boxes for the two identical objects, all with :math:`M = 1`. The ghost boxes 1 and 2 cover only unlit tiles
    (sum = 0) and are removed. The real boxes 0 and 3 cover lit tiles and are kept. Zoom: ``litPixelCount`` comes
    from the spans, :math:`\min(P_r, P_c) = 6`, the lit pixels of the box. The sum of the covered tiles is 8,
    because the right tile also holds another object; it is used only for the lit-tile check.

Step 4: Calculate the Cost
~~~~~~~~~~~~~~~~~~~~~~~~~~

For each box, the algorithm calculates the cost (the scaled intensity)

.. math::

    S = \frac{I_\text{box}}{A^{\alpha} \cdot M \cdot \left(1 + d / d_0\right)^{g}},
    \qquad A = \text{width} \cdot \text{height}

where

- :math:`\alpha` is ``alphaAreaPruneScaling``,
- :math:`M` is the mismatch factor of Step 2,
- :math:`d` is the distance from the box center :math:`(\text{col} + \text{width}/2, \; \text{row} +
  \text{height}/2)` to the reference point,
- :math:`d_0` is ``distanceScale`` and :math:`g` is ``distanceExponent``.

When ``bypassCostFunction`` is ``True``, the cost function is bypassed: the algorithm does not do this step,
and :math:`S` is zero for each box. :math:`\alpha`, ``distanceScale`` and ``distanceExponent`` then have no
effect.

Area Term
^^^^^^^^^

The exponent :math:`\alpha` is in :math:`[-1, 1]`. The table that follows shows the effect of :math:`\alpha`
when :math:`M = 1` and :math:`g = 0`.

.. list-table:: Effect of alphaAreaPruneScaling
    :widths: 20 25 55
    :header-rows: 1

    * - :math:`\alpha`
      - Cost :math:`S`
      - First box
    * - -1
      - :math:`I \cdot A`
      - The box with the larger product of intensity and area. Large boxes are preferred.
    * - 0 (default)
      - :math:`I`
      - The brighter box. The area has no effect.
    * - 1
      - :math:`I / A`
      - The box with the larger mean intensity per pixel. Small boxes are preferred.

Distance Term
^^^^^^^^^^^^^

The distance term :math:`(1 + d / d_0)^g` is 1 or more. It is exactly 1 for a box centered on the reference point,
and it increases with the distance. Thus, it decreases the cost of the boxes that are far from the reference point.

- :math:`d_0` sets what distance is "far". :math:`d / d_0` has no unit.
- :math:`g` sets how much the distance counts. :math:`g = 0` turns the term off. The default is 0. A larger
  :math:`g` gives a larger penalty to the boxes far from the reference point. For example, a box at
  :math:`d = d_0` keeps half of its cost with :math:`g = 1`, and a quarter with :math:`g = 2`.

Step 5: Sort the Boxes
~~~~~~~~~~~~~~~~~~~~~~

The algorithm sorts the boxes by the cost :math:`S`, from the highest to the lowest.

- When two boxes have the same :math:`S`, the box nearer to the reference point is first. The algorithm uses the
  square of the distance, because only the order is necessary.
- When the cost function is bypassed, the algorithm sorts the boxes by the distance only, from the nearest to the
  farthest. Boxes at the same distance stay in the order of Step 2. Thus, the box of the nearer row span is first.
- The sort is stable, so boxes with the same :math:`S` and the same distance also stay in the order of Step 2.

Step 6: Keep the First Two Boxes
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The algorithm keeps the first ``ROI_CANDIDATES_OUT_MAX`` (2) boxes of the sorted list. It sets the entries after
these boxes to zero. Thus, a reader of the full array does not see the removed boxes.

Assumptions and Limitations
---------------------------

- **Some ghost boxes stay.** The mismatch factor decreases the cost of a ghost box, but it does not remove the box.
  When two objects have almost the same lit pixel count and intensity, each box gets :math:`M \approx 1`. If the
  two objects are in the same lit tile, Step 3 also keeps the ghost boxes. A ghost box can then be R1 or R2.
- **A bright ghost box can be first.** :math:`M` divides the cost by a maximum of 3. Thus, a ghost box with more than
  3 times the cost of the real box is still first.
- **A real box can get a large mismatch factor.** When one span contains two objects, its totals do not agree with
  one object. The real box of the target then gets a large :math:`M` and a lower cost.
- **A far, bright object can be R1.** With :math:`g = 0` (the default), the distance to the reference point is only
  a tie-break. A bright object or streak far from the reference point can then be R1, ahead of the target. This
  also occurs when a streak shares columns (or rows) with the target: the spans merge, the box of the target becomes
  as wide as the streak, and with :math:`\alpha = 1` its cost decreases. A distance term (:math:`g > 0`) puts the
  target first again.
- **numberOfPixels and intensity can be too large.** :math:`\min(P_r, P_c)` and :math:`\min(I_r, I_c)` include the
  lit pixels outside the box on its rows and on its columns. When the target shares rows with one object and
  columns with another, both sums include other pixels, and ``numberOfPixels`` and ``intensity`` are larger than
  the values for the box alone.
- **The module does not have a minimum object size.** A single lit pixel, for example a hot pixel or a star, has a
  small area. With :math:`\alpha = 1` its cost can be high, and it can become R1.
