# Camera views (development version)

Build with cargo build --locked, then run from the repository root:

```sh
target/debug/hard camera-plan examples/camera/robot.hard --profile default >plan.json
```

This is an offline compiler. It never opens a device. The optional Linux
bridge in ros2/shareio.c reads /preview/plan.json, starts the private
/preview/shareio inventory process for v2, and requests frames only when
a matching DDS reader appears. Use one bridge per isolated container.
The inventory process exits with the bridge. Capture closes on the last
subscriber. Stream recovery follows the provider policy. A separate
calibrated ShareIO build with SubscribeView support is required. The
bridge is outside the Cargo build and does not grant actuator access.

| Option | Meaning |
| --- | --- |
| resolution | native input dimensions or an even width and height from 160×120 through 1280×720 |
| fov | native or horizontal degrees (10 through 140). Add fallback native to permit a narrower view when unsupported |
| crop | none fits a native view with padding, center fills by cropping. A numeric FOV requires none |
| fps | publication limit, 1–30, default 15 |
| calibration | auto, required for rectified output |
| encoder | auto uses the host-selected encoder, cpu forces libjpeg-turbo |
| quality | JPEG quality 1–95, default 80 |

Roles have no model constraint. Bind them to USB ports or exact IDs in
/bundle/spec/.camera/slots.json. The bridge publishes matched CompressedImage
and CameraInfo on /sensors/camera/ROLE/rgb/image_rect/compressed and
/sensors/camera/ROLE/rgb/camera_info. Use the actual published K matrix.
For a centered view, fx = width / (2 tan(horizontal_FOV / 2)).
The camera example does not estimate stereo or mounting transforms.

Build on a ROS Jazzy host with libjson-c-dev and libjpeg-turbo headers:

```sh
source /opt/ros/jazzy/setup.bash
gcc -O2 -pthread $(printf ' -I%s' /opt/ros/jazzy/include/*/) ros2/shareio.c \
  -L/opt/ros/jazzy/lib -lrcl -lrcutils -lsensor_msgs__rosidl_typesupport_c \
  -ljson-c -ldl -ljpeg -o camera
```

Use a private read-only probe directory and writable calibration cache.
Set SHAREIO_PIXEL_FORMAT=YCBCR and SHAREIO_PROVIDERS to the absolute
probe directory. See [optional Jetson support](../../ros2/nvjpg.md).

## Optional stereo-derived left view

`target/debug/hard camera-plan examples/camera/robot.hard --profile stereo`
compiles a v3 plan. In this mode `projection factory` and
`rectification stereo` go together. Specify the output size and omit FOV
and center cropping. ShareIO can derive the projection from the matching ZED HD factory
settings. Older providers require a compiled profile for the device and size. Use the
default profile for interchangeable cameras.

The output is an already rectified left image with matching CameraInfo
in a separate ROLE_rectified_optical_frame. Account for the rotation
between this frame and the physical camera before projecting into the robot
frame. The bridge does not publish TF, a right image or depth.
