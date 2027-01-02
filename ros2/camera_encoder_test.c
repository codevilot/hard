// Exercise the production path without camera or ROS access.
#define _GNU_SOURCE
#include "camera_encoder.h"
#include <time.h>
static unsigned char pixels[640 * 480 * 3];
static double micros(clockid_t clock) {
  struct timespec t;
  clock_gettime(clock, &t);
  return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}
int main(int argc, char **argv) {
  if (argc != 2)
    return 2;
  bool want_nv = !strcmp(argv[1], "nvjpg");
  for (int y = 0; y < 480; y++)
    for (int x = 0; x < 640; x++) {
      unsigned char *p = pixels + 3 * (y * 640 + x);
      p[0] = (x * 3 + y * 5) % 256;
      p[1] = 80 + x % 80;
      p[2] = 96 + y % 64;
    }
  init_camera_encoder();
  double wall = 0, cpu = 0;
  for (int i = 0; i <= 300; i++) {
    unsigned char *data;
    unsigned long len;
    bool nv = encode_camera(pixels, true, 80, 640, 480, true, &data, &len);
    if (nv != want_nv || len < 4 || data[0] != 255 || data[1] != 216)
      return 1;
    if (!i) {
      struct jpeg_decompress_struct d;
      struct jpeg_error_mgr err;
      d.err = jpeg_std_error(&err);
      jpeg_create_decompress(&d);
      jpeg_mem_src(&d, data, len);
      if (jpeg_read_header(&d, TRUE) != JPEG_HEADER_OK ||
          d.image_width != 640 || d.image_height != 480 ||
          d.num_components != 3)
        return 1;
      jpeg_start_decompress(&d);
      unsigned char row[640 * 3];
      JSAMPROW line = row;
      while (d.output_scanline < 480)
        jpeg_read_scanlines(&d, &line, 1);
      if (!jpeg_finish_decompress(&d) || err.num_warnings)
        return 1;
      jpeg_destroy_decompress(&d);
      wall = micros(CLOCK_MONOTONIC);
      cpu = micros(CLOCK_PROCESS_CPUTIME_ID);
    }
    release_camera(nv, data);
  }
  fprintf(stderr, "%s us/frame wall %.1f CPU %.1f\n", argv[1],
          (micros(CLOCK_MONOTONIC) - wall) / 300,
          (micros(CLOCK_PROCESS_CPUTIME_ID) - cpu) / 300);
  close_camera_encoder();
}
