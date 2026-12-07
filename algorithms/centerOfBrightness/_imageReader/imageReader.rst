Executive Summary
-----------------

The ``ImageReaderInterface`` defines a common API for reading and pre-processing images for the
center-of-brightness module. Two concrete implementations are provided:

- **ImageReaderFromFile** — reads images from disk via OpenCV.
- **ImageReaderFromMessage** — reads images from a :ref:`CameraImageMsgF32Payload` message containing encoded
  image bytes.

Both implementations share the same image-processing pipeline: BGR-to-grayscale conversion, box blur and
binary thresholding. The output is a single-channel 8-bit image where bright pixels are 255 and all others are 0.


Interface
---------

``ImageReaderInterface`` is an abstract base class with two pure virtual methods:

.. list-table:: Interface Methods
    :widths: 30 70
    :header-rows: 1

    * - Method
      - Description
    * - ``getCurrentImageTimeTag(previousTimeTag)``
      - Returns the new image time tag if a newer image is available, or 0 otherwise.
    * - ``getImage()``
      - Reads and processes the image, then returns the thresholded image (``CV_8UC1``). Returns an empty
        image if no image is available.


Image Processing Pipeline
-------------------------

Both implementations perform the following steps inside ``getImage``:

#. **Load image** — from file (``ImageReaderFromFile``) or from an encoded byte buffer in a message
   (``ImageReaderFromMessage``).
#. **Convert to grayscale** — ``cv::cvtColor`` with ``COLOR_BGR2GRAY``.
#. **Box blur** — ``cv::blur`` with a kernel of size ``blurSize × blurSize`` pixels.
#. **Binary threshold** — pixels with intensity above ``pixelThreshold`` are set to 255; all others
   are set to 0.

The region of interest is not used by the reader. The center of brightness algorithm selects the bright pixels
within the region of interest.


ImageReaderFromFile
-------------------

Reads images from disk using ``cv::imread``.

.. list-table:: Configuration
    :widths: 30 15 55
    :header-rows: 1

    * - Setter / Getter
      - Units
      - Description
    * - ``setFileName`` / ``getFileName``
      - \-
      - Path to the image file to read. Must be set before calling ``getImage``.
    * - ``setBlurSize`` / ``getBlurSize``
      - px
      - Box blur kernel size. Set to 1 for no blurring.
    * - ``setPixelThreshold`` / ``getPixelThreshold``
      - \-
      - Binary threshold value (0–255). Pixels brighter than this are detected.

``getCurrentImageTimeTag`` always returns 1 (file-based reader has no freshness tracking).

Python example::

    reader = centerOfBrightnessF32.ImageReaderFromFile()
    reader.setFileName("/path/to/image.png")
    reader.setBlurSize(5)
    reader.setPixelThreshold(50)


ImageReaderFromMessage
----------------------

Reads images from a :ref:`CameraImageMsgF32Payload` message. The payload must contain a pointer to
encoded image bytes (JPEG or PNG) and set ``valid = 1``.

.. list-table:: Configuration
    :widths: 30 15 55
    :header-rows: 1

    * - Setter / Getter
      - Units
      - Description
    * - ``setBlurSize`` / ``getBlurSize``
      - px
      - Box blur kernel size. Set to 1 for no blurring.
    * - ``setPixelThreshold`` / ``getPixelThreshold``
      - \-
      - Binary threshold value (0–255). Pixels brighter than this are detected.

.. list-table:: Messages
    :widths: 25 25 50
    :header-rows: 1

    * - Msg Variable Name
      - Msg Type
      - Description
    * - imageInMsg
      - :ref:`CameraImageMsgF32Payload`
      - Input message containing encoded image bytes and metadata.

``getCurrentImageTimeTag`` reads the message and compares ``timeTag`` against the provided
``previousImageTimeTag``. Returns the new time tag if newer, 0 otherwise.

Python example::

    reader = centerOfBrightnessF32.ImageReaderFromMessage()
    reader.setBlurSize(5)
    reader.setPixelThreshold(50)
    reader.imageInMsg.subscribeTo(cameraImageMsg)
