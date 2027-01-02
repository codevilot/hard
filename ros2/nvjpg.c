// Optional Linux/AArch64 plugin for Jetson Linux R36.4.3.
// Use the Jetson Multimedia API libjpeg-8b headers, not system jpeglib.h.
// libnvjpeg and libjpeg-turbo have incompatible ABIs with overlapping symbol
// names. Use local deep binding with a single libc and free via this API.
// Keep the library loaded until the process exits (pthread key destructor).
#include <arm_neon.h>
#include <stdio.h>
#include <jpeglib.h>
#include <pthread.h>
#include <setjmp.h>
#include <stdlib.h>

#ifndef TEGRA_ACCELERATE
#error "Build with -DTEGRA_ACCELERATE and Jetson Multimedia API headers"
#endif

enum { MAX_PIXELS = 1280 * 720, CAPACITY = MAX_PIXELS * 4 };

struct encoder {
  struct jpeg_compress_struct jpeg;
  struct jpeg_error_mgr errors;
  jmp_buf escape;
  unsigned char *output;
  unsigned long size;
  unsigned char planes[MAX_PIXELS * 3 / 2];
};

static pthread_once_t once = PTHREAD_ONCE_INIT;
static pthread_key_t key;
static int key_failed;

static void on_error(j_common_ptr jpeg) {
  struct encoder *e = (struct encoder *)jpeg;
  longjmp(e->escape, 1);
}

static void release(void *context) {
  struct encoder *e = context;
  if (!e)
    return;
  if (setjmp(e->escape) == 0 && e->jpeg.mem)
    jpeg_destroy_compress(&e->jpeg);
  free(e->output);
  free(e);
}

static void init_key(void) { key_failed = pthread_key_create(&key, release); }

void hard_nvjpg_close(void) {
  if (pthread_once(&once, init_key) || key_failed)
    return;
  struct encoder *e = pthread_getspecific(key);
  if (e && pthread_setspecific(key, NULL) == 0)
    release(e);
}

void hard_nvjpg_free(unsigned char *data) { free(data); }

// Full-range packed YCbCr 4:4:4 to planar 4:2:0, rounded 2x2 chroma average.
static void unpack(const unsigned char *src, unsigned char *planes, int W,
                   int H) {
  int N = W * H;
  for (int i = 0; i < N; i += 2 * W) {
    for (int x = 0; x < W; x += 16) {
      uint8x16x3_t a = vld3q_u8(src + 3 * (i + x));
      uint8x16x3_t b = vld3q_u8(src + 3 * (i + x + W));
      vst1q_u8(planes + i + x, a.val[0]);
      vst1q_u8(planes + i + x + W, b.val[0]);
      for (int c = 1; c <= 2; c++) {
        uint16x8_t sum = vpadalq_u8(vpaddlq_u8(a.val[c]), b.val[c]);
        vst1_u8(planes + N + (c - 1) * N / 4 + i / 4 + x / 2,
                vrshrn_n_u16(sum, 2));
      }
    }
  }
}

static int encode(struct encoder *e, const unsigned char *src, int quality,
                  int W, int H) {
  int N = W * H;
  struct jpeg_compress_struct *c = &e->jpeg;
  if (setjmp(e->escape))
    return -1;
  if (!c->mem) {
    c->err = jpeg_std_error(&e->errors);
    c->err->error_exit = on_error;
    jpeg_create_compress(c);
  }

  unpack(src, e->planes, W, H);
  e->size = CAPACITY;
  e->output = malloc(e->size);
  if (!e->output)
    return -1;
  jpeg_mem_dest(c, &e->output, &e->size);
  c->image_width = W;
  c->image_height = H;
  c->input_components = 3;
  c->in_color_space = JCS_YCbCr;
  jpeg_set_defaults(c);
  jpeg_set_quality(c, quality, TRUE);
  jpeg_set_hardware_acceleration_parameters_enc(c, TRUE, CAPACITY, 0, 0);
  c->raw_data_in = TRUE;
  jpeg_start_compress(c, TRUE);
  if (c->err->msg_code)
    return -1;

  for (int i = 0; i < H; i += 16) {
    JSAMPROW y[16], u[8], v[8];
    JSAMPARRAY planes[] = {y, u, v};
    for (int k = 0; k < 16; k++)
      y[k] = e->planes + ((i + k < H) ? i + k : H - 1) * W;
    for (int k = 0; k < 8; k++) {
      u[k] =
          e->planes + N + ((i / 2 + k < H / 2) ? i / 2 + k : H / 2 - 1) * W / 2;
      v[k] = u[k] + N / 4;
    }
    if (jpeg_write_raw_data(c, planes, 16) != 16)
      return -1;
  }
  jpeg_finish_compress(c);
  if (c->err->num_warnings || !e->output || e->size < 4 || e->size > CAPACITY ||
      e->output[0] != 255 || e->output[1] != 216 ||
      e->output[e->size - 2] != 255 || e->output[e->size - 1] != 217)
    return -1;
  return 0;
}

// One tightly packed YCbCr frame. Width must be a multiple of 16.
int hard_nvjpg_encode_view(const unsigned char *src, int W, int H, int quality,
                           unsigned char **out, unsigned long *len) {
  if (!out || !len)
    return -1;
  *out = NULL;
  *len = 0;
  if (!src || W < 160 || W > 1280 || (W % 16) || H < 120 || H > 720 ||
      (H % 2) || quality < 1 || quality > 95 || pthread_once(&once, init_key) ||
      key_failed)
    return -1;
  struct encoder *e = pthread_getspecific(key);
  if (!e) {
    e = calloc(1, sizeof(*e));
    if (!e || pthread_setspecific(key, e)) {
      free(e);
      return -1;
    }
  }
  if (encode(e, src, quality, W, H)) {
    hard_nvjpg_close();
    return -1;
  }
  *out = e->output;
  *len = e->size;
  e->output = NULL;
  return 0;
}

int hard_nvjpg_encode(const unsigned char *src, int quality,
                      unsigned char **out, unsigned long *len) {
  return hard_nvjpg_encode_view(src, 640, 480, quality, out, len);
}
