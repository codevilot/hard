// Synthetic smoke test. No cameras, ROS, files or privileged hardware controls.
// Output is decoded with system libjpeg in a separate link namespace.
#define _GNU_SOURCE
#ifdef NDEBUG
#error "Build this test with assertions enabled"
#endif
#include <assert.h>
#include <dlfcn.h>
#include <stdio.h>
#include <jpeglib.h>
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <time.h>

enum { WIDTH = 640, HEIGHT = 480, PIXELS = WIDTH * HEIGHT, FRAMES = 300 };
static unsigned char src[3 * PIXELS];
static int (*encode)(const unsigned char *, int, unsigned char **,
                     unsigned long *);
static void (*release)(unsigned char *);
static void (*shutdown_encoder)(void);

static double us(clockid_t id) {
  struct timespec t;
  assert(clock_gettime(id, &t) == 0);
  return t.tv_sec * 1e6 + t.tv_nsec * .001;
}

static double verify(unsigned char *data, unsigned long size) {
  struct jpeg_decompress_struct d;
  struct jpeg_error_mgr err;
  d.err = jpeg_std_error(&err);
  jpeg_create_decompress(&d);
  jpeg_mem_src(&d, data, size);
  assert(jpeg_read_header(&d, TRUE) == JPEG_HEADER_OK);
  d.out_color_space = JCS_YCbCr;
  assert(jpeg_start_decompress(&d));
  assert(d.output_width == WIDTH && d.output_height == HEIGHT &&
         d.output_components == 3);
  double error = 0;
  while (d.output_scanline < HEIGHT) {
    unsigned char row[WIDTH * 3];
    JSAMPROW p = row;
    int pos = d.output_scanline * WIDTH * 3;
    assert(jpeg_read_scanlines(&d, &p, 1) == 1);
    for (int i = 0; i < WIDTH * 3; i++) {
      int diff = src[pos + i] - row[i];
      error += diff * diff;
    }
  }
  assert(jpeg_finish_decompress(&d) && !d.err->num_warnings);
  jpeg_destroy_decompress(&d);
  return 10 * log10(255. * 255. * 3 * PIXELS / error);
}

static void *run(void *arg) {
  int hw = arg != NULL;
  struct jpeg_compress_struct c = {0};
  struct jpeg_error_mgr err;
  c.err = jpeg_std_error(&err);
  jpeg_create_compress(&c);
  double start = 0, cpu = 0;
  for (int i = 0; i <= FRAMES; i++) {
    unsigned char *out = NULL;
    unsigned long n = 0;
    if (hw) {
      assert(encode(src, 80, &out, &n) == 0);
    } else {
      jpeg_mem_dest(&c, &out, &n);
      c.image_width = WIDTH;
      c.image_height = HEIGHT;
      c.input_components = 3;
      c.in_color_space = JCS_YCbCr;
      jpeg_set_defaults(&c);
      jpeg_set_quality(&c, 80, TRUE);
      jpeg_start_compress(&c, TRUE);
      while (c.next_scanline < HEIGHT) {
        JSAMPROW row = src + 3 * WIDTH * c.next_scanline;
        assert(jpeg_write_scanlines(&c, &row, 1) == 1);
      }
      jpeg_finish_compress(&c);
    }
    if (!i) {
      double quality = verify(out, n);
      assert(quality > 35.);
      printf("warmup PSNR=%.2f dB bytes=%lu\n", quality, n);
    }
    if (hw)
      release(out);
    else
      free(out);
    if (!i) {
      start = us(CLOCK_MONOTONIC);
      cpu = us(CLOCK_THREAD_CPUTIME_ID);
    }
  }
  printf("%s %d frames wall %.1f CPU %.1f us/frame\n", hw ? "nvjpg" : "turbo",
         FRAMES, (us(CLOCK_MONOTONIC) - start) / FRAMES,
         (us(CLOCK_THREAD_CPUTIME_ID) - cpu) / FRAMES);
  jpeg_destroy_compress(&c);
  if (hw)
    shutdown_encoder();
  return NULL;
}

int main(void) {
  void *h = dlopen("./nvjpg.so", RTLD_NOW | RTLD_LOCAL | RTLD_DEEPBIND);
  if (!h) {
    fprintf(stderr, "%s\n", dlerror());
    return 1;
  }
  encode = dlsym(h, "hard_nvjpg_encode");
  release = dlsym(h, "hard_nvjpg_free");
  shutdown_encoder = dlsym(h, "hard_nvjpg_close");
  assert(encode && release && shutdown_encoder);
  unsigned char *out = NULL;
  unsigned long n = 0;
  assert(encode(NULL, 80, &out, &n) != 0);
  assert(encode(src, 96, &out, &n) != 0);
  assert(!out && !n);
  for (int i = 0; i < PIXELS; i++) {
    src[i * 3] = (i % WIDTH + i / WIDTH) / 4 + (rand() % 24);
    src[i * 3 + 1] = i % WIDTH / 8 + 80;
    src[i * 3 + 2] = i / WIDTH / 8 + 95;
  }
  run(NULL);
  run(h);
  pthread_t a, b;
  assert(!pthread_create(&a, NULL, run, h));
  assert(!pthread_create(&b, NULL, run, h));
  assert(!pthread_join(a, NULL));
  assert(!pthread_join(b, NULL));
  return 0;
}
