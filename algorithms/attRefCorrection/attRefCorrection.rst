.. raw:: latex

    {\LARGE \textbf{attRefCorrection}}

Executive Summary
-----------------
This module applies one fixed rotation to an input reference frame :math:`\mathcal R_0` and gives the output
reference frame :math:`\mathcal R`. The rotation comes from the MRP ``sigma_RR0`` and the ``direction``:

- ``Direct`` applies :math:`[RR_0] = [M(\mathbf\sigma)]`.
- ``Transposed`` applies :math:`[RR_0] = [M(\mathbf\sigma)]^T = [M(-\mathbf\sigma)]`. Use it for an MRP that is stored in the opposite
  sense, so that the module applies the inverse of the given rotation.

:math:`\mathcal R` is fixed in :math:`\mathcal R_0`, so the angular velocity and the angular acceleration go through
unchanged. All math uses single precision (float32).

Module Architecture
-------------------

- The **adapter** (``attRefCorrection.h``/``.cpp``) is the SysModel class. It reads and writes
  ``AttRefMsgF32Payload``, builds an ``AttRefCorrectionConfig`` from its public properties in ``reset()``, and
  constructs the algorithm.
- The **algorithm** (``attRefCorrectionAlgorithm.h``/``.cpp``) has no framework dependencies. Its ``update()``
  takes ``AttRefCorrectionAttRef`` and returns ``AttRefCorrectionAttRef``. It holds no state other than its
  configuration.
- The **C shim** (``attRefCorrectionAlgorithm_c.h``/``.cpp``) wraps the algorithm for Ada. The direction is the C
  enum ``CorrectionDirection_c`` in ``attRefCorrectionTypes.h``.

Adapter Layer
^^^^^^^^^^^^^

.. list-table:: Module I/O Messages
    :widths: 20 30 50
    :header-rows: 1

    * - Msg Variable Name
      - Msg Type
      - Description
    * - attRefInMsg
      - :ref:`AttRefMsgF32Payload`
      - Required input reference :math:`\mathbf\sigma_{\mathcal{R}_0/\mathcal{N}}`,
        :math:`{}^{\mathcal N}{\mathbf\omega}_{\mathcal{R}_0/\mathcal{N}}`,
        :math:`{}^{\mathcal N}{\dot{\mathbf\omega}}_{\mathcal{R}_0/\mathcal{N}}`
    * - attRefOutMsg
      - :ref:`AttRefMsgF32Payload`
      - Output reference :math:`\mathbf\sigma_{\mathcal{R}/\mathcal{N}}`,
        :math:`{}^{\mathcal N}{\mathbf\omega}_{\mathcal{R}/\mathcal{N}}`,
        :math:`{}^{\mathcal N}{\dot{\mathbf\omega}}_{\mathcal{R}/\mathcal{N}}`

.. list-table:: Module Configuration Properties
    :widths: 25 20 10 15 30
    :header-rows: 1

    * - Property
      - Type
      - Units
      - Default
      - Bounds
    * - sigma_RR0
      - Eigen::Vector3f
      - [-]
      - zero
      - Must be finite. An MRP with norm greater than 1 is stored as its shadow set
    * - direction
      - CorrectionDirection
      - [-]
      - Direct
      - Must be ``Direct`` or ``Transposed``

Set the properties before ``reset()``. ``updateState()`` and ``reconfigure()`` throw ``XmeraLifecycleException``
before ``reset()``::

    module = attRefCorrectionF32.AttRefCorrection()
    module.modelTag = "attRefCorrection"
    module.sigma_RR0 = [0.0, 0.0, 0.4142]  # 90 deg about z
    module.direction = attRefCorrectionF32.CorrectionDirection_Transposed
    module.attRefInMsg.subscribeTo(att_ref_msg)

To change the rotation at runtime, set the properties and call ``reconfigure()``. The new rotation applies at the next
update.

Algorithm Layer
---------------

.. math:: [RN] = [RR_0]\,[R_0 N]

.. math::

    {}^{\mathcal N}{\mathbf\omega}_{\mathcal{R}/\mathcal{N}} = {}^{\mathcal N}{\mathbf\omega}_{\mathcal{R}_0/\mathcal{N}},
    \qquad
    {}^{\mathcal N}{\dot{\mathbf\omega}}_{\mathcal{R}/\mathcal{N}} = {}^{\mathcal N}{\dot{\mathbf\omega}}_{\mathcal{R}_0/\mathcal{N}}

The algorithm calculates :math:`[RR_0]` when it receives a configuration. ``Transposed`` uses the negated MRP. The output MRP comes from the DCM
:math:`[RN]`, so its norm is not more than 1.

Tests
-----

- ``test_attRefCorrection.cpp``: direct and transposed regression against a double-precision closed-form DCM, a zero
  rotation, a known ``Transposed`` rotation, ``setConfig``, the shadow set, and the configuration checks.
- ``test_attRefCorrection_fuzz.cpp``: the regression over random inputs, an output MRP norm of at most 1, ``Transposed``
  undoes ``Direct``, and ``Transposed`` equals ``Direct`` with the negated MRP.
- ``test_attRefCorrection.py``: the adapter in a simulation with both directions, with and without ``reconfigure()``.
