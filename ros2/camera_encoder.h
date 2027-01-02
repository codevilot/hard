#pragma once
// Optional Jetson plugin. Keep vendor libjpeg symbols and allocations isolated.
#include <dlfcn.h>
#include <stdio.h>
#include <jpeglib.h>
#include <link.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

static struct {
  int (*encode)(const unsigned char *, int, int, int, unsigned char **,
                unsigned long *);
  void (*release)(unsigned char *);
  void (*close)(void);
} nvjpg;
static _Thread_local bool cpu_only;
static _Thread_local bool nv_active;

static void init_camera_encoder(void) {
  const char *mode = getenv("HARD_CAMERA_ENCODER");
  if (!mode || strcmp(mode, "nvjpg"))
    return;
  void *module =
      dlopen("/preview/nvjpg.so", RTLD_LOCAL | RTLD_NOW | RTLD_DEEPBIND);
  if (!module) {
    fprintf(stderr, "NVJPG unavailable, using CPU: %s\n", dlerror());
    return;
  }
  nvjpg.release = dlsym(module, "hard_nvjpg_free");
  nvjpg.close = dlsym(module, "hard_nvjpg_close");
  if (nvjpg.release && nvjpg.close)
    nvjpg.encode = dlsym(module, "hard_nvjpg_encode_view");
  if (!nvjpg.encode)
    fprintf(stderr, "NVJPG plugin incompatible, using CPU\n");
}

static void close_camera_encoder(void) {
  if (nv_active)
    nvjpg.close();
  nv_active = false;
}

static void release_camera(bool accelerated, unsigned char *data) {
  if (accelerated)
    nvjpg.release(data);
  else
    free(data);
}

// Returns the allocator identity for release_camera.
static bool encode_camera(unsigned char *pixels, bool yuv, int quality,
                          int width, int height, bool use_nv,
                          unsigned char **out, unsigned long *len) {
  *out = NULL;
  *len = 0;
  if (use_nv && width % 16 == 0 && yuv && nvjpg.encode && !cpu_only) {
    if (nvjpg.encode(pixels, width, height, quality, out, len) == 0) {
      if (!nv_active)
        fprintf(stderr, "NVJPG active\n");
      nv_active = true;
      return true;
    }
    close_camera_encoder();
    cpu_only = true;
    fprintf(stderr, "NVJPG failed, using CPU for this worker\n");
    *out = NULL;
    *len = 0;
  }
  struct jpeg_compress_struct c;
  struct jpeg_error_mgr err;
  c.err = jpeg_std_error(&err);
  jpeg_create_compress(&c);
  jpeg_mem_dest(&c, out, len);
  c.image_width = width;
  c.image_height = height;
  c.input_components = yuv ? 3 : 4;
  c.in_color_space = yuv ? JCS_YCbCr : JCS_EXT_BGRA;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, quality, TRUE);
  jpeg_start_compress(&c, TRUE);
  while (c.next_scanline < c.image_height) {
    JSAMPROW line = pixels + width * c.input_components * c.next_scanline;
    jpeg_write_scanlines(&c, &line, 1);
  }
  jpeg_finish_compress(&c);
  jpeg_destroy_compress(&c);
  return false;
}
