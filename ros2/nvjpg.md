# Optional Jetson NVJPG encoder

This plugin targets the AArch64 Jetson Linux R36.4.3 Multimedia API. Build
on the target against its matching NVIDIA headers and host driver. The
[NVIDIA encoder reference](https://docs.nvidia.com/jetson/archives/r36.4.3/ApiReference/classNvJPEGEncoder.html)
describes the planar YUV420 input supported by the memory-backed encoder.
The plugin converts each full-range packed YCbCr input into I420
with NEON and maintains one encoder per calling thread. It never opens a
camera or uses GStreamer.

## Build and verify

Run from the directory containing these source files. Set JETSON_API to
the directory containing include/libjpeg-8b. The matching
nvidia-l4t-jetson-multimedia-api package can also be extracted under a
temporary directory with dpkg-deb -x without a system installation.

```sh
JETSON_API=${JETSON_API:-/usr/src/jetson_multimedia_api}
gcc -O3 -Wall -Wextra -Werror -pthread -fPIC -shared -DTEGRA_ACCELERATE \
  -I"$JETSON_API/include/libjpeg-8b" nvjpg.c -L/usr/lib/aarch64-linux-gnu/nvidia \
  -lnvjpeg -Wl,-z,defs -o nvjpg.so
gcc -O3 -Wall -Wextra -Werror -pthread nvjpg_test.c -ljpeg -ldl -lm -o nvjpg_test
cat /sys/bus/platform/devices/*nvjpg/power/runtime_active_time
timeout 15 ./nvjpg_test
cat /sys/bus/platform/devices/*nvjpg/power/runtime_active_time
```

The test links system libjpeg and loads the plugin in a separate glibc
link namespace. It validates one warm-up JPEG per run with a software decoder,
then measures 300 encodes at quality 80. The two final runs use concurrent
threads. The CPU metric measures the calling thread only. Runtime power
counters provide an additional check on an otherwise idle board. Synthetic
timings do not measure startup or end-to-end frame latency.

## Integration boundaries

The bridge loads the plugin with RTLD_LOCAL and RTLD_DEEPBIND on glibc.
This gives vendor JPEG symbols precedence within the plugin while
retaining a single libc for thread-local keys. A separate dlmopen namespace
crashed in the ROS process during integration testing.
Pass packed YCbCr, width, height and quality to hard_nvjpg_encode_view. Width must be divisible by 16 and height must be even.
On success, release the JPEG via hard_nvjpg_free in the same plugin.
Call hard_nvjpg_close on the worker thread when a session ends. The module
must stay loaded through thread teardown. A load failure or a returned
encoding error allows a CPU fallback. A vendor driver crash or hang cannot
be contained by symbol isolation. Test the exact target runtime before
enabling acceleration. Do not bundle system driver libraries in the plugin.
