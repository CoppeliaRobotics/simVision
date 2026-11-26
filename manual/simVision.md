# Vision plugin API reference

API functions for performing simple image processing, and handling special types of vision algorithms.

## Alphabetical list

- [simVision.addBuffer1ToWorkImg](#addBuffer1ToWorkImg)
- [simVision.addWorkImgToBuffer1](#addWorkImgToBuffer1)
- [simVision.binaryWorkImg](#binaryWorkImg)
- [simVision.blobDetectionOnWorkImg](#blobDetectionOnWorkImg)
- [simVision.buffer1ToWorkImg](#buffer1ToWorkImg)
- [simVision.buffer2ToWorkImg](#buffer2ToWorkImg)
- [simVision.changedPixelsOnWorkImg](#changedPixelsOnWorkImg)
- [simVision.circularCutWorkImg](#circularCutWorkImg)
- [simVision.colorSegmentationOnWorkImg](#colorSegmentationOnWorkImg)
- [simVision.coordinatesFromWorkImg](#coordinatesFromWorkImg)
- [simVision.createVelodyneHDL64E](#createVelodyneHDL64E)
- [simVision.createVelodyneVPL16](#createVelodyneVPL16)
- [simVision.destroyVelodyneHDL64E](#destroyVelodyneHDL64E)
- [simVision.destroyVelodyneVPL16](#destroyVelodyneVPL16)
- [simVision.distort](#distort)
- [simVision.edgeDetectionOnWorkImg](#edgeDetectionOnWorkImg)
- [simVision.handleAnaglyphStereo](#handleAnaglyphStereo)
- [simVision.handleSpherical](#handleSpherical)
- [simVision.handleVelodyneHDL64E](#handleVelodyneHDL64E)
- [simVision.handleVelodyneVPL16](#handleVelodyneVPL16)
- [simVision.horizontalFlipWorkImg](#horizontalFlipWorkImg)
- [simVision.intensityScaleOnWorkImg](#intensityScaleOnWorkImg)
- [simVision.matrix3x3OnWorkImg](#matrix3x3OnWorkImg)
- [simVision.matrix5x5OnWorkImg](#matrix5x5OnWorkImg)
- [simVision.multiplyWorkImgWithBuffer1](#multiplyWorkImgWithBuffer1)
- [simVision.normalizeWorkImg](#normalizeWorkImg)
- [simVision.rectangularCutWorkImg](#rectangularCutWorkImg)
- [simVision.resizeWorkImg](#resizeWorkImg)
- [simVision.rotateWorkImg](#rotateWorkImg)
- [simVision.scaleAndOffsetWorkImg](#scaleAndOffsetWorkImg)
- [simVision.selectiveColorOnWorkImg](#selectiveColorOnWorkImg)
- [simVision.sensorDepthMapToWorkImg](#sensorDepthMapToWorkImg)
- [simVision.sensorImgToWorkImg](#sensorImgToWorkImg)
- [simVision.sharpenWorkImg](#sharpenWorkImg)
- [simVision.shiftWorkImg](#shiftWorkImg)
- [simVision.subtractBuffer1FromWorkImg](#subtractBuffer1FromWorkImg)
- [simVision.subtractWorkImgFromBuffer1](#subtractWorkImgFromBuffer1)
- [simVision.swapBuffers](#swapBuffers)
- [simVision.swapWorkImgWithBuffer1](#swapWorkImgWithBuffer1)
- [simVision.uniformImgToWorkImg](#uniformImgToWorkImg)
- [simVision.velodyneDataFromWorkImg](#velodyneDataFromWorkImg)
- [simVision.verticalFlipWorkImg](#verticalFlipWorkImg)
- [simVision.workImgToBuffer1](#workImgToBuffer1)
- [simVision.workImgToBuffer2](#workImgToBuffer2)
- [simVision.workImgToSensorDepthMap](#workImgToSensorDepthMap)
- [simVision.workImgToSensorImg](#workImgToSensorImg)

## Handling special types of sensors

- [simVision.createVelodyneHDL64E](#createVelodyneHDL64E)
- [simVision.createVelodyneVPL16](#createVelodyneVPL16)
- [simVision.destroyVelodyneHDL64E](#destroyVelodyneHDL64E)
- [simVision.destroyVelodyneVPL16](#destroyVelodyneVPL16)
- [simVision.distort](#distort)
- [simVision.handleAnaglyphStereo](#handleAnaglyphStereo)
- [simVision.handleSpherical](#handleSpherical)
- [simVision.handleVelodyneHDL64E](#handleVelodyneHDL64E)
- [simVision.handleVelodyneVPL16](#handleVelodyneVPL16)

## Simple image handling and processing

- [simVision.addBuffer1ToWorkImg](#addBuffer1ToWorkImg)
- [simVision.addWorkImgToBuffer1](#addWorkImgToBuffer1)
- [simVision.binaryWorkImg](#binaryWorkImg)
- [simVision.blobDetectionOnWorkImg](#blobDetectionOnWorkImg)
- [simVision.buffer1ToWorkImg](#buffer1ToWorkImg)
- [simVision.buffer2ToWorkImg](#buffer2ToWorkImg)
- [simVision.changedPixelsOnWorkImg](#changedPixelsOnWorkImg)
- [simVision.circularCutWorkImg](#circularCutWorkImg)
- [simVision.colorSegmentationOnWorkImg](#colorSegmentationOnWorkImg)
- [simVision.coordinatesFromWorkImg](#coordinatesFromWorkImg)
- [simVision.edgeDetectionOnWorkImg](#edgeDetectionOnWorkImg)
- [simVision.horizontalFlipWorkImg](#horizontalFlipWorkImg)
- [simVision.intensityScaleOnWorkImg](#intensityScaleOnWorkImg)
- [simVision.matrix3x3OnWorkImg](#matrix3x3OnWorkImg)
- [simVision.matrix5x5OnWorkImg](#matrix5x5OnWorkImg)
- [simVision.multiplyWorkImgWithBuffer1](#multiplyWorkImgWithBuffer1)
- [simVision.normalizeWorkImg](#normalizeWorkImg)
- [simVision.rectangularCutWorkImg](#rectangularCutWorkImg)
- [simVision.resizeWorkImg](#resizeWorkImg)
- [simVision.rotateWorkImg](#rotateWorkImg)
- [simVision.scaleAndOffsetWorkImg](#scaleAndOffsetWorkImg)
- [simVision.selectiveColorOnWorkImg](#selectiveColorOnWorkImg)
- [simVision.sensorDepthMapToWorkImg](#sensorDepthMapToWorkImg)
- [simVision.sensorImgToWorkImg](#sensorImgToWorkImg)
- [simVision.sharpenWorkImg](#sharpenWorkImg)
- [simVision.shiftWorkImg](#shiftWorkImg)
- [simVision.subtractBuffer1FromWorkImg](#subtractBuffer1FromWorkImg)
- [simVision.subtractWorkImgFromBuffer1](#subtractWorkImgFromBuffer1)
- [simVision.swapBuffers](#swapBuffers)
- [simVision.swapWorkImgWithBuffer1](#swapWorkImgWithBuffer1)
- [simVision.uniformImgToWorkImg](#uniformImgToWorkImg)
- [simVision.velodyneDataFromWorkImg](#velodyneDataFromWorkImg)
- [simVision.verticalFlipWorkImg](#verticalFlipWorkImg)
- [simVision.workImgToBuffer1](#workImgToBuffer1)
- [simVision.workImgToBuffer2](#workImgToBuffer2)
- [simVision.workImgToSensorDepthMap](#workImgToSensorDepthMap)
- [simVision.workImgToSensorImg](#workImgToSensorImg)

## Commands

### <a name="addBuffer1ToWorkImg" id="addBuffer1ToWorkImg"></a> <a name="simVision.addBuffer1ToWorkImg" id="simVision.addBuffer1ToWorkImg"></a> simVision.addBuffer1ToWorkImg

Performs a pixel wise addition between the *work image* and buffer *buffer1*, and stores the result in the *work image*.

#### Synopsis:

```lua
simVision.addBuffer1ToWorkImg(int handle)
```

```python
simVision.addBuffer1ToWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[addWorkImgToBuffer1](#addWorkImgToBuffer1), [subtractBuffer1FromWorkImg](#subtractBuffer1FromWorkImg)

### <a name="addWorkImgToBuffer1" id="addWorkImgToBuffer1"></a> <a name="simVision.addWorkImgToBuffer1" id="simVision.addWorkImgToBuffer1"></a> simVision.addWorkImgToBuffer1

Performs a pixel wise addition between the *work image* and buffer *buffer1*, and stores the result in buffer *buffer1*.

#### Synopsis:

```lua
simVision.addWorkImgToBuffer1(int handle)
```

```python
simVision.addWorkImgToBuffer1(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[addBuffer1ToWorkImg](#addBuffer1ToWorkImg), [subtractWorkImgFromBuffer1](#subtractWorkImgFromBuffer1)

### <a name="binaryWorkImg" id="binaryWorkImg"></a> <a name="simVision.binaryWorkImg" id="simVision.binaryWorkImg"></a> simVision.binaryWorkImg

Transforms the *work image* into a binary image, with optional triggering.

#### Synopsis:

```lua
int trigger,buffer packedPacket=simVision.binaryWorkImg(int handle,float threshold,float oneProportion,float oneTol,float xCenter,float xCenterTol,float yCenter,float yCenterTol,float orient,float orientTol,float roundness,bool enableTrigger,float[3] overlayColor={1.0,0.0,1.0})
```

```python
int trigger,bytes packedPacket=simVision.binaryWorkImg(int handle,float threshold,float oneProportion,float oneTol,float xCenter,float xCenterTol,float yCenter,float yCenterTol,float orient,float orientTol,float roundness,bool enableTrigger,list overlayColor=[1.0,0.0,1.0])
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **threshold** (float): the threshold for binary 0 or binary 1.
- **oneProportion** (float): the nominal binary 1 pixels relative amount (0-1), for triggering.
- **oneTol** (float): the allowed tolerance for *oneProportion*.
- **xCenter** (float): the nominal x center of binary 1 pixels (0-1), for triggering.
- **xCenterTol** (float): the allowed tolerance for *xCenter*.
- **yCenter** (float): the nominal y center of binary 1 pixels (0-1), for triggering.
- **yCenterTol** (float): the allowed tolerance for *yCenter*.
- **orient** (float): the nominal orientation, in radians, of the bounding box around binary 1 pixels (0-1), for triggering.
- **orientTol** (float): the allowed tolerance for *orient*.
- **roundness** (float): the nominal roundness value of the bounding box around binary 1 pixels (0-1), for triggering.
- **enableTrigger** (bool): if true and the triggering conditions are met, then return value *trigger* will be true.
- **overlayColor** (float[3], default: {1.0,0.0,1.0}): an overlay color used to visualize triggering conditions. Set to nil for no overlay.

#### Return values:

- **trigger** (int): true if the filter has triggered.
- **packedPacket** (buffer): a packed packet (use sim.unpackFloatTable to unpack) containing:
  - a) the binary image *proportion* value
  - b) the binary image *posX* value
  - c) the binary image *posY* value
  - d) the binary image *angle* value
  - e) the binary image *roundness* value

### <a name="blobDetectionOnWorkImg" id="blobDetectionOnWorkImg"></a> <a name="simVision.blobDetectionOnWorkImg" id="simVision.blobDetectionOnWorkImg"></a> simVision.blobDetectionOnWorkImg

Performs blob detection on the *work image*.

#### Synopsis:

```lua
int trigger,buffer packedPacket=simVision.blobDetectionOnWorkImg(int handle,float threshold,float minBlobSize,bool diffColor,float[3] overlayColor={1.0,0.0,1.0})
```

```python
int trigger,bytes packedPacket=simVision.blobDetectionOnWorkImg(int handle,float threshold,float minBlobSize,bool diffColor,list overlayColor=[1.0,0.0,1.0])
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **threshold** (float): the intensity threshold for a pixel to be considered *on*.
- **minBlobSize** (float): the minimum size of a blob (in relation to the total image surface).
- **diffColor** (bool): if true then each blob will be represented in a different color.
- **overlayColor** (float[3], default: {1.0,0.0,1.0}): an overlay color used to visualize the blobs. Set to nil for no overlay.

#### Return values:

- **trigger** (int): always false. Not used.
- **packedPacket** (buffer): a packed packet (use sim.unpackFloatTable to unpack) containing:
  - a) the number of detected blobs
  - b) the number of values returned for each blob
  - then for each blob:
  - c.1) the blob relative size
  - c.2) the blob orientation
  - c.3) the blob relative position X
  - c.4) the blob relative position Y
  - c.5) the blob bounding box relative width
  - c.6) the blob bounding box relative height

### <a name="buffer1ToWorkImg" id="buffer1ToWorkImg"></a> <a name="simVision.buffer1ToWorkImg" id="simVision.buffer1ToWorkImg"></a> simVision.buffer1ToWorkImg

Copies buffer *buffer1* to the *work image*.

#### Synopsis:

```lua
simVision.buffer1ToWorkImg(int handle)
```

```python
simVision.buffer1ToWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[buffer2ToWorkImg](#buffer2ToWorkImg), [workImgToBuffer1](#workImgToBuffer1), [swapBuffers](#swapBuffers), [swapWorkImgWithBuffer1](#swapWorkImgWithBuffer1)

### <a name="buffer2ToWorkImg" id="buffer2ToWorkImg"></a> <a name="simVision.buffer2ToWorkImg" id="simVision.buffer2ToWorkImg"></a> simVision.buffer2ToWorkImg

Copies buffer *buffer2* to the *work image*.

#### Synopsis:

```lua
simVision.buffer2ToWorkImg(int handle)
```

```python
simVision.buffer2ToWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[buffer1ToWorkImg](#buffer1ToWorkImg), [workImgToBuffer2](#workImgToBuffer2), [swapBuffers](#swapBuffers)

### <a name="changedPixelsOnWorkImg" id="changedPixelsOnWorkImg"></a> <a name="simVision.changedPixelsOnWorkImg" id="simVision.changedPixelsOnWorkImg"></a> simVision.changedPixelsOnWorkImg

Returns the pixels that changed the *work image*, from one frame to the next.

#### Synopsis:

```lua
int trigger,buffer packedPacket=simVision.changedPixelsOnWorkImg(int handle,float threshold)
```

```python
int trigger,bytes packedPacket=simVision.changedPixelsOnWorkImg(int handle,float threshold)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **threshold** (float): the minimum intensity variation for a pixel to have changed.

#### Return values:

- **trigger** (int): always false. Not used.
- **packedPacket** (buffer): a packed packet (use sim.unpackFloatTable to unpack) containing for each changed pixel:
  - a.1) 1 if the pixel became brighter, -1 otherwise
  - a.2) the x coordinate of the pixel
  - a.3) the y coordinate of the pixel

### <a name="circularCutWorkImg" id="circularCutWorkImg"></a> <a name="simVision.circularCutWorkImg" id="simVision.circularCutWorkImg"></a> simVision.circularCutWorkImg

Performs a circular cut on the *work image*.

#### Synopsis:

```lua
simVision.circularCutWorkImg(int handle,float radius,bool toBuffer1)
```

```python
simVision.circularCutWorkImg(int handle,float radius,bool toBuffer1)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **radius** (float): the radius of the disc, expressed proportionally to the image resolution. Pixels outside of the disc's bounds are removed.
- **toBuffer1** (bool): if true, then the removed pixels are copied to buffer *buffer1*.

#### Return values:

No return values

### <a name="colorSegmentationOnWorkImg" id="colorSegmentationOnWorkImg"></a> <a name="simVision.colorSegmentationOnWorkImg" id="simVision.colorSegmentationOnWorkImg"></a> simVision.colorSegmentationOnWorkImg

Performs a color segmentation on the *work image*.

#### Synopsis:

```lua
simVision.colorSegmentationOnWorkImg(int handle,float colorDistance)
```

```python
simVision.colorSegmentationOnWorkImg(int handle,float colorDistance)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **colorDistance** (float): the color distance to be used as threshold.

#### Return values:

No return values

### <a name="coordinatesFromWorkImg" id="coordinatesFromWorkImg"></a> <a name="simVision.coordinatesFromWorkImg" id="simVision.coordinatesFromWorkImg"></a> simVision.coordinatesFromWorkImg

Extracts coordinates from the *work image* (based on the view field of a vision sensor).

#### Synopsis:

```lua
int trigger,buffer packedPacket,buffer colorData=simVision.coordinatesFromWorkImg(int handle,int[2] pointCount,bool angularSpace,bool returnColorData)
```

```python
int trigger,bytes packedPacket,bytes colorData=simVision.coordinatesFromWorkImg(int handle,list pointCount,bool angularSpace,bool returnColorData)
```

#### Parameters:

- **handle** (int): handle of the vision sensor. Can be combined with sim.handleflag_abscoords in order to retrieve points relative to the absolute reference frame, instead of the vision sensor reference frame.
- **pointCount** (int[2]): the desired point count along X and Y.
- **angularSpace** (bool): whether the point sampling happens in the cartesian or angular space (within a given direction).
- **returnColorData** (bool): whether to also return color data for each point. If true, then the vision sensor's image data should be located in buffer *buffer1*.

#### Return values:

- **trigger** (int): always false. Not used.
- **packedPacket** (buffer): a packed packet (use sim.unpackFloatTable to unpack) containing:
  - a) the number of points along X
  - b) the number of points along Y
  - then for each points:
  - c.1) the x coordinate of the point
  - c.2) the y coordinate of the point
  - c.3) the z coordinate of the point
  - c.4) the distance to the point
- **colorData** (buffer): optional color data (use sim.unpackUInt8Table to unpack) containing RGB triplets for each point.

### <a name="createVelodyneHDL64E" id="createVelodyneHDL64E"></a> <a name="simVision.createVelodyneHDL64E" id="simVision.createVelodyneHDL64E"></a> simVision.createVelodyneHDL64E

Creates a handle for generating data similar to a Velodyne HDL64E.

#### Synopsis:

```lua
int handle=simVision.createVelodyneHDL64E(int[4] visionSensorHandles,float frequency,int options=0,int pointSize=2,float[2] coloring_closeFarDist={1,5},float displayScalingFactor=1,int pointCloudHandle=-1)
```

```python
int handle=simVision.createVelodyneHDL64E(list visionSensorHandles,float frequency,int options=0,int pointSize=2,list coloring_closeFarDist=[1,5],float displayScalingFactor=1,int pointCloudHandle=-1)
```

#### Parameters:

- **rgbVisionSensorHandle** (int[4]): handle of a passive vision sensor, receiving the computed RGB image.
- **visionSensorHandles** (int[4]): the handles of 4 active vision sensors, looking to the front, left, rear and right.
- **frequency** (float): the rotation frequency.
- **options** (int, default: 0): bit-coded options:
  - bit0 set (i.e. 1): do not display points
  - bit1 set( i.e. 2): display only current points.
  - bit2 set( i.e. 4): returned data is polar (otherwise cartesian).
  - bit3 set( i.e. 8): displayed points are emissive.
- **pointSize** (int, default: 2): the size of the displayed points, in pixels.
- **coloring_closeFarDist** (float[2], default: {1,5}): the close and far distances, used to adjust intensity coloring.
- **displayScalingFactor** (float, default: 1): a scaling factor applied radially to each point. Can be used to bring points slightly closer to the sensor, to avoid points being hidden behind surfaces due to depth map resolution.
- **pointCloudHandle** (int, default: -1): the optional handle of a point cloud object (that will be in charge of displaying the detected points.

#### Return values:

- **handle** (int): the created Velodyne HDL64E handle.

#### See also:

[destroyVelodyneHDL64E](#destroyVelodyneHDL64E), [handleVelodyneHDL64E](#handleVelodyneHDL64E)

### <a name="createVelodyneVPL16" id="createVelodyneVPL16"></a> <a name="simVision.createVelodyneVPL16" id="simVision.createVelodyneVPL16"></a> simVision.createVelodyneVPL16

Creates a handle for generating data similar to a Velodyne VPL16.

#### Synopsis:

```lua
int handle=simVision.createVelodyneVPL16(int[4] visionSensorHandles,float frequency,int options=0,int pointSize=2,float[2] coloring_closeFarDist={1,5},float displayScalingFactor=1,int pointCloudHandle=-1)
```

```python
int handle=simVision.createVelodyneVPL16(list visionSensorHandles,float frequency,int options=0,int pointSize=2,list coloring_closeFarDist=[1,5],float displayScalingFactor=1,int pointCloudHandle=-1)
```

#### Parameters:

- **rgbVisionSensorHandle** (int[4]): handle of a passive vision sensor, receiving the computed RGB image.
- **visionSensorHandles** (int[4]): the handles of 4 active vision sensors, looking to the front, left, rear and right.
- **frequency** (float): the rotation frequency.
- **options** (int, default: 0): bit-coded options:
  - bit0 set (i.e. 1): do not display points
  - bit1 set( i.e. 2): display only current points.
  - bit2 set( i.e. 4): returned data is polar (otherwise cartesian).
  - bit3 set( i.e. 8): displayed points are emissive.
- **pointSize** (int, default: 2): the size of the displayed points, in pixels.
- **coloring_closeFarDist** (float[2], default: {1,5}): the close and far distances, used to adjust intensity coloring.
- **displayScalingFactor** (float, default: 1): a scaling factor applied radially to each point. Can be used to bring points slightly closer to the sensor, to avoid points being hidden behind surfaces due to depth map resolution.
- **pointCloudHandle** (int, default: -1): the optional handle of a point cloud object (that will be in charge of displaying the detected points.

#### Return values:

- **handle** (int): the created Velodyne VPL16 handle.

#### See also:

[destroyVelodyneVPL16](#destroyVelodyneVPL16), [handleVelodyneVPL16](#handleVelodyneVPL16)

### <a name="destroyVelodyneHDL64E" id="destroyVelodyneHDL64E"></a> <a name="simVision.destroyVelodyneHDL64E" id="simVision.destroyVelodyneHDL64E"></a> simVision.destroyVelodyneHDL64E

Deletes a Velodyne HDL64E handle previously created with [createVelodyneHDL64E](#createVelodyneHDL64E).

#### Synopsis:

```lua
simVision.destroyVelodyneHDL64E(int velodyneHandle)
```

```python
simVision.destroyVelodyneHDL64E(int velodyneHandle)
```

#### Parameters:

- **velodyneHandle** (int): a handle previously returned by [createVelodyneHDL64E](#createVelodyneHDL64E).

#### Return values:

No return values

### <a name="destroyVelodyneVPL16" id="destroyVelodyneVPL16"></a> <a name="simVision.destroyVelodyneVPL16" id="simVision.destroyVelodyneVPL16"></a> simVision.destroyVelodyneVPL16

Deletes a Velodyne VPL16 handle previously created with [createVelodyneVPL16](#createVelodyneVPL16).

#### Synopsis:

```lua
simVision.destroyVelodyneVPL16(int velodyneHandle)
```

```python
simVision.destroyVelodyneVPL16(int velodyneHandle)
```

#### Parameters:

- **velodyneHandle** (int): a handle previously returned by [createVelodyneVPL16](#createVelodyneVPL16).

#### Return values:

No return values

### <a name="distort" id="distort"></a> <a name="simVision.distort" id="simVision.distort"></a> simVision.distort

Transforms (distorts) a vision sensor image via pixel remapping.

#### Synopsis:

```lua
simVision.distort(int visionSensorHandle,int[] pixelMap=nil,float[] depthScalings=nil)
```

```python
simVision.distort(int visionSensorHandle,list pixelMap=None,list depthScalings=None)
```

#### Parameters:

- **visionSensorHandle** (int): the handle of the vision sensor.
- **pixelMap** (int[], default: nil): a table containing indices to new pixel positions. Should be of size resX*resY. Consecutive, incremental indices (starting at 0) represents the identity transformation. Can be omitted if a map was previously provided and doesn't need change.
- **depthScaling** (float[], default: nil): an optional table containing scaling factors for each depth value.

#### Return values:

No return values

### <a name="edgeDetectionOnWorkImg" id="edgeDetectionOnWorkImg"></a> <a name="simVision.edgeDetectionOnWorkImg" id="simVision.edgeDetectionOnWorkImg"></a> simVision.edgeDetectionOnWorkImg

Applies an edge detection filter to the *work image*.

#### Synopsis:

```lua
simVision.edgeDetectionOnWorkImg(int handle,float threshold)
```

```python
simVision.edgeDetectionOnWorkImg(int handle,float threshold)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **threshold** (float): the threshold value.

#### Return values:

No return values

#### See also:

[matrix3x3OnWorkImg](#matrix3x3OnWorkImg), [matrix5x5OnWorkImg](#matrix5x5OnWorkImg)

### <a name="handleAnaglyphStereo" id="handleAnaglyphStereo"></a> <a name="simVision.handleAnaglyphStereo" id="simVision.handleAnaglyphStereo"></a> simVision.handleAnaglyphStereo

Allows to generate an anaglyph stereo image from two individual vision sensors (for the left and right eye).

#### Synopsis:

```lua
simVision.handleAnaglyphStereo(int rgbVisionSensorHandle,int[2] handlesOfTwoVisionSensors,float[6] leftAndRightColors=nil)
```

```python
simVision.handleAnaglyphStereo(int rgbVisionSensorHandle,list handlesOfTwoVisionSensors,list leftAndRightColors=None)
```

#### Parameters:

- **rgbVisionSensorHandle** (int): handle of a passive vision sensor, receiving the computed RGB image.
- **handlesOfTwoVisionSensors** (int[2]): the handles of two active vision sensors (for the left and right eye).
- **leftAndRightColors** (float[6], default: nil): the colors for the left and right eye rendering.

#### Return values:

No return values

### <a name="handleSpherical" id="handleSpherical"></a> <a name="simVision.handleSpherical" id="simVision.handleSpherical"></a> simVision.handleSpherical

Allows to generate an RGB and/or depth image that covers all directions, i.e. spherical vision, based on the input of 6 individual vision sensors, each looking into a different and perpendicular direction.

#### Synopsis:

```lua
simVision.handleSpherical(int rgbVisionSensorHandle,int[6] handlesOfSixVisionSensors,float horizontalAngle,float verticalAngle,int depthVisionSensorHandle=-1)
```

```python
simVision.handleSpherical(int rgbVisionSensorHandle,list handlesOfSixVisionSensors,float horizontalAngle,float verticalAngle,int depthVisionSensorHandle=-1)
```

#### Parameters:

- **rgbVisionSensorHandle** (int): handle of a passive vision sensor, receiving the computed RGB spherical image.
- **handlesOfSixVisionSensors** (int[6]): the handles of 6 mutually perpendicular, looking into a different direction active vision sensors.
- **horizontalAngle** (float): the desired horizontal view angle, in radians (e.g. 2*math.pi).
- **horizontalAngle** (float): the desired vertical view angle, in radians (e.g. math.pi).
- **depthVisionSensorHandle** (int, default: -1): handle of a passive vision sensor, receiving the computed depth image representation of the spherical depth map.

#### Return values:

No return values

### <a name="handleVelodyneHDL64E" id="handleVelodyneHDL64E"></a> <a name="simVision.handleVelodyneHDL64E" id="simVision.handleVelodyneHDL64E"></a> simVision.handleVelodyneHDL64E

Handles a velodyne HDL64E sensor (i.e. generates and displays detection points.

#### Synopsis:

```lua
buffer points,buffer colors=simVision.handleVelodyneHDL64E(int velodyneHandle,float dt)
```

```python
bytes points,bytes colors=simVision.handleVelodyneHDL64E(int velodyneHandle,float dt)
```

#### Parameters:

- **velodyneHandle** (int): a handle previously returned by [createVelodyneHDL64E](#createVelodyneHDL64E) that should be combined with sim.handleflag_codedstring. Can also be combined with sim.handleflag_abscoords to retrieve points relative to the absolute reference frame, instead of the reference frame of the sensor
- **dt** (float): the time duration since last call to this function. Typically the simulation time step.

#### Return values:

- **points** (buffer): a coded string containing the detected points.
- **colors** (buffer): a coded string containing the colors of each point (3 byte values for each point (RGB)). The colors are only returned if the Velodyne model is appropriately configured.

#### See also:

[createVelodyneHDL64E](#createVelodyneHDL64E)

### <a name="handleVelodyneVPL16" id="handleVelodyneVPL16"></a> <a name="simVision.handleVelodyneVPL16" id="simVision.handleVelodyneVPL16"></a> simVision.handleVelodyneVPL16

Handles a velodyne VPL16 sensor (i.e. generates and displays detection points.

#### Synopsis:

```lua
buffer points,buffer colors=simVision.handleVelodyneVPL16(int velodyneHandle,float dt)
```

```python
bytes points,bytes colors=simVision.handleVelodyneVPL16(int velodyneHandle,float dt)
```

#### Parameters:

- **velodyneHandle** (int): a handle previously returned by [createVelodyneVPL16](#createVelodyneVPL16) that should be combined with sim.handleflag_codedstring. Can also be combined with sim.handleflag_abscoords to retrieve points relative to the absolute reference frame, instead of the reference frame of the sensor
- **dt** (float): the time duration since last call to this function. Typically the simulation time step.

#### Return values:

- **points** (buffer): a table containing the detected points, or a coded string.
- **colors** (buffer): a coded string containing the colors of each point (3 byte values for each point (RGB)). The colors are only returned if the Velodyne model is appropriately configured.

#### See also:

[createVelodyneVPL16](#createVelodyneVPL16)

### <a name="horizontalFlipWorkImg" id="horizontalFlipWorkImg"></a> <a name="simVision.horizontalFlipWorkImg" id="simVision.horizontalFlipWorkImg"></a> simVision.horizontalFlipWorkImg

Horizontally flips the *work image*.

#### Synopsis:

```lua
simVision.horizontalFlipWorkImg(int handle)
```

```python
simVision.horizontalFlipWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[verticalFlipWorkImg](#verticalFlipWorkImg)

### <a name="intensityScaleOnWorkImg" id="intensityScaleOnWorkImg"></a> <a name="simVision.intensityScaleOnWorkImg" id="simVision.intensityScaleOnWorkImg"></a> simVision.intensityScaleOnWorkImg

Transforms the *work image* into an intensity representation.

#### Synopsis:

```lua
simVision.intensityScaleOnWorkImg(int handle,float start,float end,bool greyscale)
```

```python
simVision.intensityScaleOnWorkImg(int handle,float start,float end,bool greyscale)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **start** (float): the value representing the minimum intensity.
- **end** (float): the value representing the maximum intensity.
- **greyscale** (bool): if true, the output is a grey scale image, otherwise it is a color coded intensity image.

#### Return values:

No return values

### <a name="matrix3x3OnWorkImg" id="matrix3x3OnWorkImg"></a> <a name="simVision.matrix3x3OnWorkImg" id="simVision.matrix3x3OnWorkImg"></a> simVision.matrix3x3OnWorkImg

Applies a 3X3 matrix filter to the *work image*.

#### Synopsis:

```lua
simVision.matrix3x3OnWorkImg(int handle,int passes,float multiplier,float[9] matrix)
```

```python
simVision.matrix3x3OnWorkImg(int handle,int passes,float multiplier,list matrix)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **passes** (int): the number of desired filter passes.
- **multiplier** (float): a matrix multiplier.
- **matrix** (float[9]): the 3X3 matrix.

#### Return values:

No return values

### <a name="matrix5x5OnWorkImg" id="matrix5x5OnWorkImg"></a> <a name="simVision.matrix5x5OnWorkImg" id="simVision.matrix5x5OnWorkImg"></a> simVision.matrix5x5OnWorkImg

Applies a 5X5 matrix filter to the *work image*.

#### Synopsis:

```lua
simVision.matrix5x5OnWorkImg(int handle,int passes,float multiplier,float[25] matrix)
```

```python
simVision.matrix5x5OnWorkImg(int handle,int passes,float multiplier,list matrix)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **passes** (int): the int of desired filter passes.
- **multiplier** (float): a matrix multiplier.
- **matrix** (float[25]): the 5X5 matrix.

#### Return values:

No return values

### <a name="multiplyWorkImgWithBuffer1" id="multiplyWorkImgWithBuffer1"></a> <a name="simVision.multiplyWorkImgWithBuffer1" id="simVision.multiplyWorkImgWithBuffer1"></a> simVision.multiplyWorkImgWithBuffer1

Multiplies (pixel wise) the *work image* with buffer *buffer1*, and stores the result in the *work image*.

#### Synopsis:

```lua
simVision.multiplyWorkImgWithBuffer1(int handle)
```

```python
simVision.multiplyWorkImgWithBuffer1(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

### <a name="normalizeWorkImg" id="normalizeWorkImg"></a> <a name="simVision.normalizeWorkImg" id="simVision.normalizeWorkImg"></a> simVision.normalizeWorkImg

Normalizes the *work image*.

#### Synopsis:

```lua
simVision.normalizeWorkImg(int handle)
```

```python
simVision.normalizeWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

### <a name="rectangularCutWorkImg" id="rectangularCutWorkImg"></a> <a name="simVision.rectangularCutWorkImg" id="simVision.rectangularCutWorkImg"></a> simVision.rectangularCutWorkImg

Performs a rectangular cut on the *work image*.

#### Synopsis:

```lua
simVision.rectangularCutWorkImg(int handle,float[2] rectangle,bool toBuffer1)
```

```python
simVision.rectangularCutWorkImg(int handle,list rectangle,bool toBuffer1)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **rectangle** (float[2]): the x/y size of the rectangle, expressed proportionally to the image resolution. Pixels outside of the rectangle's bounds are removed.
- **toBuffer1** (bool): if true, then the removed pixels are copied to buffer *buffer1*.

#### Return values:

No return values

### <a name="resizeWorkImg" id="resizeWorkImg"></a> <a name="simVision.resizeWorkImg" id="simVision.resizeWorkImg"></a> simVision.resizeWorkImg

Scales the *work image*. The resolution remains same.

#### Synopsis:

```lua
simVision.resizeWorkImg(int handle,float[2] scaling)
```

```python
simVision.resizeWorkImg(int handle,list scaling)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **scaling** (float[2]): the x/y scaling.

#### Return values:

No return values

### <a name="rotateWorkImg" id="rotateWorkImg"></a> <a name="simVision.rotateWorkImg" id="simVision.rotateWorkImg"></a> simVision.rotateWorkImg

Performs a rotation of the *work image*.

#### Synopsis:

```lua
simVision.rotateWorkImg(int handle,float angle)
```

```python
simVision.rotateWorkImg(int handle,float angle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **angle** (float): the rotation angle in radians.

#### Return values:

No return values

### <a name="scaleAndOffsetWorkImg" id="scaleAndOffsetWorkImg"></a> <a name="simVision.scaleAndOffsetWorkImg" id="simVision.scaleAndOffsetWorkImg"></a> simVision.scaleAndOffsetWorkImg

Shifts and scales colors of the *work image*, in the RGB or HSL space: colorOut=postOffset+(colorIn+preOffset)*scaling

#### Synopsis:

```lua
simVision.scaleAndOffsetWorkImg(int handle,float[3] colorPreOffset,float[3] colorScaling,float[3] colorPostOffset,bool rgbSpace)
```

```python
simVision.scaleAndOffsetWorkImg(int handle,list colorPreOffset,list colorScaling,list colorPostOffset,bool rgbSpace)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **colorPreOffset** (float[3]): the pre-offset, in RGB or HSL space.
- **colorScaling** (float[3]): the scaling, in RGB or HSL space.
- **colorPostOffset** (float[3]): the post-offset, in RGB or HSL space.
- **rgbSpace** (bool): if true, values are in the RGB space, otherwise they are in the HSL space.

#### Return values:

No return values

### <a name="selectiveColorOnWorkImg" id="selectiveColorOnWorkImg"></a> <a name="simVision.selectiveColorOnWorkImg" id="simVision.selectiveColorOnWorkImg"></a> simVision.selectiveColorOnWorkImg

Selects a specific color in the RGB or HSL space of the *work image*.

#### Synopsis:

```lua
simVision.selectiveColorOnWorkImg(int handle,float[3] nominalColor,float[3] colorTolerance,bool rgbSpace,bool keepColor,bool toBuffer1)
```

```python
simVision.selectiveColorOnWorkImg(int handle,list nominalColor,list colorTolerance,bool rgbSpace,bool keepColor,bool toBuffer1)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **nominalColor** (float[3]): the nominal color to select, in RGB or HSL space.
- **colorTolerance** (float[3]): the tolerance around the nominal color, in RGB or HSL space.
- **rgbSpace** (bool): if true, values are in the RGB space, otherwise they are in the HSL space.
- **keepColor** (bool): if true, the specified color is kept, otherwise it is removed.
- **toBuffer1** (bool): if true, the removed color is copied to buffer *buffer1*.

#### Return values:

No return values

### <a name="sensorDepthMapToWorkImg" id="sensorDepthMapToWorkImg"></a> <a name="simVision.sensorDepthMapToWorkImg" id="simVision.sensorDepthMapToWorkImg"></a> simVision.sensorDepthMapToWorkImg

Copies the depth buffer acquired by a vision sensor to the *work image* (buffer used for image processing).

#### Synopsis:

```lua
simVision.sensorDepthMapToWorkImg(int handle)
```

```python
simVision.sensorDepthMapToWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[sensorImgToWorkImg](#sensorImgToWorkImg), [workImgToSensorImg](#workImgToSensorImg)

### <a name="sensorImgToWorkImg" id="sensorImgToWorkImg"></a> <a name="simVision.sensorImgToWorkImg" id="simVision.sensorImgToWorkImg"></a> simVision.sensorImgToWorkImg

Copies the RGB image acquired by a vision sensor to the *work image* (buffer used for image processing).

#### Synopsis:

```lua
simVision.sensorImgToWorkImg(int handle)
```

```python
simVision.sensorImgToWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[sensorDepthMapToWorkImg](#sensorDepthMapToWorkImg), [workImgToSensorImg](#workImgToSensorImg)

### <a name="sharpenWorkImg" id="sharpenWorkImg"></a> <a name="simVision.sharpenWorkImg" id="simVision.sharpenWorkImg"></a> simVision.sharpenWorkImg

Sharpens the *work image*.

#### Synopsis:

```lua
simVision.sharpenWorkImg(int handle)
```

```python
simVision.sharpenWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[matrix3x3OnWorkImg](#matrix3x3OnWorkImg), [matrix5x5OnWorkImg](#matrix5x5OnWorkImg)

### <a name="shiftWorkImg" id="shiftWorkImg"></a> <a name="simVision.shiftWorkImg" id="simVision.shiftWorkImg"></a> simVision.shiftWorkImg

Shifts the *work image*.

#### Synopsis:

```lua
simVision.shiftWorkImg(int handle,float[2] shift,bool wrap)
```

```python
simVision.shiftWorkImg(int handle,list shift,bool wrap)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **shift** (float[2]): the x/y shift amount, proportional to the image resolution (0=no shift, 1=shift by x/y resolution pixels).
- **wrap** (bool): whether parts shifted outside the image frame wrap around.

#### Return values:

No return values

### <a name="subtractBuffer1FromWorkImg" id="subtractBuffer1FromWorkImg"></a> <a name="simVision.subtractBuffer1FromWorkImg" id="simVision.subtractBuffer1FromWorkImg"></a> simVision.subtractBuffer1FromWorkImg

Subtracts (pixel wise subtraction) buffer *buffer1* from the *work image*.

#### Synopsis:

```lua
simVision.subtractBuffer1FromWorkImg(int handle)
```

```python
simVision.subtractBuffer1FromWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[subtractWorkImgFromBuffer1](#subtractWorkImgFromBuffer1), [addBuffer1ToWorkImg](#addBuffer1ToWorkImg)

### <a name="subtractWorkImgFromBuffer1" id="subtractWorkImgFromBuffer1"></a> <a name="simVision.subtractWorkImgFromBuffer1" id="simVision.subtractWorkImgFromBuffer1"></a> simVision.subtractWorkImgFromBuffer1

Subtracts (pixel wise subtraction) the *work image* from buffer *buffer1*.

#### Synopsis:

```lua
simVision.subtractWorkImgFromBuffer1(int handle)
```

```python
simVision.subtractWorkImgFromBuffer1(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[subtractBuffer1FromWorkImg](#subtractBuffer1FromWorkImg), [addWorkImgToBuffer1](#addWorkImgToBuffer1)

### <a name="swapBuffers" id="swapBuffers"></a> <a name="simVision.swapBuffers" id="simVision.swapBuffers"></a> simVision.swapBuffers

Swaps buffer *buffer1* with buffer *buffer2*.

#### Synopsis:

```lua
simVision.swapBuffers(int handle)
```

```python
simVision.swapBuffers(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[swapWorkImgWithBuffer1](#swapWorkImgWithBuffer1)

### <a name="swapWorkImgWithBuffer1" id="swapWorkImgWithBuffer1"></a> <a name="simVision.swapWorkImgWithBuffer1" id="simVision.swapWorkImgWithBuffer1"></a> simVision.swapWorkImgWithBuffer1

Swaps the *work image* with buffer *buffer1*.

#### Synopsis:

```lua
simVision.swapWorkImgWithBuffer1(int handle)
```

```python
simVision.swapWorkImgWithBuffer1(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[swapBuffers](#swapBuffers)

### <a name="uniformImgToWorkImg" id="uniformImgToWorkImg"></a> <a name="simVision.uniformImgToWorkImg" id="simVision.uniformImgToWorkImg"></a> simVision.uniformImgToWorkImg

Applies a uniform color to the *work image* (buffer used for image processing)

#### Synopsis:

```lua
simVision.uniformImgToWorkImg(int handle,float[3] color)
```

```python
simVision.uniformImgToWorkImg(int handle,list color)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.
- **color** (float[3]): a table containing the RGB-triplet for the color (in the range of 0-1).

#### Return values:

No return values

### <a name="velodyneDataFromWorkImg" id="velodyneDataFromWorkImg"></a> <a name="simVision.velodyneDataFromWorkImg" id="simVision.velodyneDataFromWorkImg"></a> simVision.velodyneDataFromWorkImg

Extracts Velodyne coordinates from the *work image* (based on the view field of a vision sensor).

#### Synopsis:

```lua
int trigger,buffer packedPacket,buffer colorData=simVision.velodyneDataFromWorkImg(int handle,int[2] pointCount,float verticalScanAngle,bool returnColorData=false)
```

```python
int trigger,bytes packedPacket,bytes colorData=simVision.velodyneDataFromWorkImg(int handle,list pointCount,float verticalScanAngle,bool returnColorData=False)
```

#### Parameters:

- **handle** (int): handle of the vision sensor. Can be combined with sim.handleflag_abscoords in order to retrieve points relative to the absolute reference frame, instead of the vision sensor reference frame.
- **pointCount** (int[2]): the desired point count along X and Y.
- **verticalScanAngle** (float): the vertical scan angle.
- **returnColorData** (bool, default: false): whether to also return color data for each point. If true, then the vision sensor's image data should be located in buffer *buffer1*.

#### Return values:

- **trigger** (int): always false. Not used.
- **packedPacket** (buffer): a packed packet (use sim.unpackFloatTable to unpack) containing:
  - a) the number of points along X
  - b) the number of points along Y
  - then for each points:
  - c.1) the x coordinate of the point
  - c.2) the y coordinate of the point
  - c.3) the z coordinate of the point
  - c.4) the distance from the sensor to the point
- **colorData** (buffer): optional color data (use sim.unpackUInt8Table to unpack) containing RGB triplets for each point.

### <a name="verticalFlipWorkImg" id="verticalFlipWorkImg"></a> <a name="simVision.verticalFlipWorkImg" id="simVision.verticalFlipWorkImg"></a> simVision.verticalFlipWorkImg

Vertically flips the *work image*.

#### Synopsis:

```lua
simVision.verticalFlipWorkImg(int handle)
```

```python
simVision.verticalFlipWorkImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[horizontalFlipWorkImg](#horizontalFlipWorkImg)

### <a name="workImgToBuffer1" id="workImgToBuffer1"></a> <a name="simVision.workImgToBuffer1" id="simVision.workImgToBuffer1"></a> simVision.workImgToBuffer1

Copies the *work image* to buffer *buffer1*.

#### Synopsis:

```lua
simVision.workImgToBuffer1(int handle)
```

```python
simVision.workImgToBuffer1(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[workImgToBuffer2](#workImgToBuffer2), [buffer1ToWorkImg](#buffer1ToWorkImg), [swapBuffers](#swapBuffers), [swapWorkImgWithBuffer1](#swapWorkImgWithBuffer1)

### <a name="workImgToBuffer2" id="workImgToBuffer2"></a> <a name="simVision.workImgToBuffer2" id="simVision.workImgToBuffer2"></a> simVision.workImgToBuffer2

Copies the *work image* to buffer *buffer2*.

#### Synopsis:

```lua
simVision.workImgToBuffer2(int handle)
```

```python
simVision.workImgToBuffer2(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[workImgToBuffer1](#workImgToBuffer1), [buffer2ToWorkImg](#buffer2ToWorkImg), [swapBuffers](#swapBuffers)

### <a name="workImgToSensorDepthMap" id="workImgToSensorDepthMap"></a> <a name="simVision.workImgToSensorDepthMap" id="simVision.workImgToSensorDepthMap"></a> simVision.workImgToSensorDepthMap

Copies the *work image* (buffer used for image processing) to a vision sensor's depth buffer (each depth buffer pixel will be averaged from the image RGB-triplet).

#### Synopsis:

```lua
simVision.workImgToSensorDepthMap(int handle)
```

```python
simVision.workImgToSensorDepthMap(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[workImgToSensorImg](#workImgToSensorImg)

### <a name="workImgToSensorImg" id="workImgToSensorImg"></a> <a name="simVision.workImgToSensorImg" id="simVision.workImgToSensorImg"></a> simVision.workImgToSensorImg

Copies the *work image* (buffer used for image processing) to a vision sensor's RGB buffer.

#### Synopsis:

```lua
simVision.workImgToSensorImg(int handle)
```

```python
simVision.workImgToSensorImg(int handle)
```

#### Parameters:

- **handle** (int): handle of the vision sensor, or sim.handle_self if the object attached to this script is the vision sensor.

#### Return values:

No return values

#### See also:

[sensorImgToWorkImg](#sensorImgToWorkImg)
