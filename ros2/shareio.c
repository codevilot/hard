// Linux ShareIO v1 and negotiated views. No vendor SDK or ROS executor.
#define _GNU_SOURCE
#include "camera_encoder.h"
#include <errno.h>
#include <fcntl.h>
#include <json-c/json.h>
#include <math.h>
#include <pthread.h>
#include <rcl/graph.h>
#include <rcl/rcl.h>
#include <sensor_msgs/msg/camera_info.h>
#include <sensor_msgs/msg/compressed_image.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

typedef struct json_object Json;
#define get(x, k) json_object_object_get(x, k)
#define str(x, k) json_object_get_string(get(x, k))
typedef struct {
  const char *role, *topic;
  char binding[512];
  unsigned revision;
  int rate, quality, width, height, out_w, out_h;
  double angle;
  bool crop, use_nv, fallback, stereo;
  char info_topic[160], frame[96];
  rcl_publisher_t image, info;
} Route;
static Route routes[4];
static pthread_rwlock_t positions = PTHREAD_RWLOCK_INITIALIZER;
static _Thread_local unsigned generation;
static int count;
static bool yuv, view;
static rcl_node_t node;
static pthread_mutex_t graph = PTHREAD_MUTEX_INITIALIZER;

static int connect_ipc(void) {
  int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0)
    return -1;
  struct timeval t = {.tv_sec = 7};
  struct sockaddr_un addr = {.sun_family = AF_UNIX,
                             .sun_path = "/tmp/shareio-0/v1.sock"};
  if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &t, sizeof t) ||
      connect(fd, (void *)&addr, sizeof addr)) {
    close(fd);
    return -1;
  }
  return fd;
}
static Json *exchange(int fd, const char *request) {
  uint32_t n = strlen(request);
  if (send(fd, &n, 4, MSG_NOSIGNAL) != 4 ||
      send(fd, request, n, MSG_NOSIGNAL) != n ||
      recv(fd, &n, 4, MSG_WAITALL) != 4 || !n || n > 2000000)
    return NULL;
  char *buf = calloc(n + 1, 1);
  if (!buf)
    return NULL;
  Json *obj =
      recv(fd, buf, n, MSG_WAITALL) == n ? json_tokener_parse(buf) : NULL;
  free(buf);
  if (obj && get(obj, "error")) {
    fprintf(stderr, "ShareIO: %.160s\n", str(obj, "error"));
    json_object_put(obj);
    return NULL;
  }
  return obj;
}
static bool matches(const char *key, const char *id, const char *path) {
  if (!strncmp(key, "id:", 3))
    return !strcmp(key + 3, id);
  if (strncmp(key, "port:", 5))
    return false;
  const char *slash = strrchr(path, '/');
  return slash && (size_t)(slash - path) == strlen(key + 5) &&
         !strncmp(key + 5, path, slash - path);
}
static bool resolve(Route *route, char id[128], double lens[4]) {
  int fd = connect_ipc();
  if (fd < 0)
    return false;
  Json *stats = exchange(fd, "\"Stats\"");
  close(fd);
  if (!stats)
    return false;
  Json *devices = get(stats, "devices");
  pthread_rwlock_rdlock(&positions);
  int found = 0;
  if (json_object_is_type(devices, json_type_array)) {
    for (size_t i = 0; i < json_object_array_length(devices); i++) {
      Json *d = json_object_array_get_idx(devices, i), *p = get(d, "pinhole");
      const char *name = str(d, "id"), *path = str(d, "physical");
      if (!name || !path || !matches(route->binding, name, path))
        continue;
      for (int j = 0; j < count; j++)
        if (&routes[j] != route && matches(routes[j].binding, name, path))
          found++;
      if (!json_object_is_type(p, json_type_array) ||
          json_object_array_length(p) != 4 || strlen(name) >= 128 ||
          strspn(name, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ012"
                       "3456789:_-") != strlen(name))
        continue;
      strcpy(id, name);
      for (int j = 0; j < 4; j++)
        lens[j] = json_object_get_double(json_object_array_get_idx(p, j));
      found++;
    }
  }
  pthread_rwlock_unlock(&positions);
  json_object_put(stats);
  return found == 1 && id[0] && lens[0] > 0 && lens[1] > 0;
}
static rosidl_runtime_c__String string_ref(char *s) {
  return (rosidl_runtime_c__String){s, strlen(s), strlen(s) + 1};
}
static bool publish(Route *r, unsigned char *pixels, int64_t us, double *k) {
  unsigned char *data = NULL;
  unsigned long length = 0;
  bool accelerated = encode_camera(pixels, yuv, r->quality, r->out_w, r->out_h,
                                   r->use_nv, &data, &length);
  sensor_msgs__msg__CompressedImage image = {0};
  sensor_msgs__msg__CameraInfo info = {0};
  image.header.frame_id = string_ref(r->frame);
  image.header.stamp.sec = us / 1000000;
  image.header.stamp.nanosec = (us % 1000000) * 1000;
  image.format = string_ref("bgr8; jpeg compressed bgr8");
  image.data = (rosidl_runtime_c__uint8__Sequence){data, length, length};
  info.header = image.header;
  info.width = r->out_w;
  info.height = r->out_h;
  info.distortion_model = string_ref("plumb_bob");
  double zero[5] = {0};
  info.d = (rosidl_runtime_c__double__Sequence){zero, 5, 5};
  info.k[0] = info.p[0] = k[0];
  info.k[4] = info.p[5] = k[1];
  info.k[2] = info.p[2] = k[2];
  info.k[5] = info.p[6] = k[3];
  info.r[0] = info.r[4] = info.r[8] = info.k[8] = info.p[10] = 1;
  bool ok = !rcl_publish(&r->info, &info, NULL) &&
            !rcl_publish(&r->image, &image, NULL);
  release_camera(accelerated, data);
  return ok;
}
static int demand(Route *r) {
  size_t a = 0, b = 0, n = 0, m = 0;
  if (rcl_count_publishers(&node, r->topic, &n) ||
      rcl_count_publishers(&node, r->info_topic, &m) || n > 1 || m > 1 ||
      rcl_publisher_get_subscription_count(&r->image, &a) ||
      rcl_publisher_get_subscription_count(&r->info, &b))
    return -1;
  return a + b > 0;
}
static void stream(Route *r, const char *id, double *k) {
  int fd = connect_ipc();
  if (fd < 0)
    return;
  char request[512], path[128];
  bool zed = !strncmp(id, "zedm:", 5) || !strncmp(id, "zed2:", 5) ||
             !strncmp(id, "zed2i:", 6);
  r->out_w = r->width ? r->width : (zed ? 1280 : 640);
  r->out_h = r->height ? r->height : (zed ? 720 : 480);
  size_t stride = (size_t)r->out_w * r->out_h * (view ? 3 : 4),
         length = 14 * stride;
  char field[48] = "null", extra[196] = "";
  if (r->angle)
    snprintf(field, sizeof field, "%.12g", r->angle);
  if (view)
    snprintf(extra, sizeof extra,
             ",{\"width\":%d,\"height\":%d,\"horizontal_deg\":%s,\"fallback_"
             "native\":%s,\"center_crop\":%s%s}",
             r->out_w, r->out_h, field, r->fallback ? "true" : "false",
             r->crop ? "true" : "false", r->stereo ? ",\"stereo\":true" : "");
  int written = snprintf(
      request, sizeof request,
      "{\"%s\":[\"%s\",{\"width\":%d,\"height\":%d,\"fps\":30,\"format\":\"%"
      "s\",\"access\":\"read\",\"client\":\"hard\",\"pid\":%d}%s]}",
      view ? "SubscribeView" : "Subscribe", id, r->out_w, r->out_h,
      yuv ? "YCBCR" : "BGRA", getpid(), extra);
  if (written < 0 || (size_t)written >= sizeof request) {
    close(fd);
    return;
  }
  Json *reply = exchange(fd, request);
  if (!reply) {
    close(fd);
    return;
  }
  double output[4];
  if (view) {
    Json *p = get(reply, "pinhole");
    if (!json_object_is_type(p, json_type_array) ||
        json_object_array_length(p) != 4 ||
        json_object_get_int64(get(reply, "slot_bytes")) != (int64_t)stride)
      goto end;
    for (int j = 0; j < 4; j++)
      output[j] = json_object_get_double(json_object_array_get_idx(p, j));
  }
  const char *gen = str(reply, "generation");
  if (!gen || strlen(gen) != 32 || strspn(gen, "0123456789abcdef") != 32)
    goto end;
  snprintf(path, sizeof path, "/tmp/shareio-0/frame-v1-%s", gen);
  int file = open(path, O_RDONLY | O_NOFOLLOW);
  struct stat st;
  if (file < 0)
    goto end;
  unsigned char *map = fstat(file, &st) || st.st_size != (off_t)length
                           ? MAP_FAILED
                           : mmap(NULL, length, PROT_READ, MAP_SHARED, file, 0);
  close(file);
  if (map == MAP_FAILED)
    goto end;
  char current[128] = {0};
  double lens[4] = {0};
  if (resolve(r, current, lens) && !strcmp(current, id) &&
      !memcmp(k, lens, sizeof lens)) {
    struct timespec due, now;
    clock_gettime(CLOCK_MONOTONIC, &due);
    unsigned frames = 0;
    while (demand(r) == 1) {
      Json *meta = exchange(fd, "\"Next\"");
      if (!meta)
        break;
      int slot = json_object_get_int(get(meta, "slot"));
      const char *g = str(meta, "generation");
      pthread_rwlock_rdlock(&positions);
      bool ok = generation == r->revision && g && !strcmp(g, gen) &&
                get(meta, "slot") && slot >= 0 && slot < 14 &&
                publish(r, map + slot * stride,
                        json_object_get_int64(get(meta, "timestamp")),
                        view ? output : k);
      pthread_rwlock_unlock(&positions);
      json_object_put(meta);
      if (!ok)
        break;
      if (!frames++)
        fprintf(stderr, "first frame %s\n", r->role);
      due.tv_nsec += 1000000000 / r->rate;
      if (due.tv_nsec >= 1000000000) {
        due.tv_sec++;
        due.tv_nsec -= 1000000000;
      }
      clock_gettime(CLOCK_MONOTONIC, &now);
      if (now.tv_sec > due.tv_sec ||
          (now.tv_sec == due.tv_sec && now.tv_nsec > due.tv_nsec))
        due = now;
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &due, NULL);
    }
  }
  close_camera_encoder();
  munmap(map, length);
end:
  json_object_put(reply);
  close(fd);
}
static bool init_route(Route *r) {
  size_t n = 0;
  if (rcl_count_publishers(&node, r->topic, &n) || n ||
      rcl_count_publishers(&node, r->info_topic, &n) || n)
    return false;
  rcl_publisher_options_t o = rcl_publisher_get_default_options();
  o.qos.depth = 1;
  r->image = rcl_get_zero_initialized_publisher();
  r->info = rcl_get_zero_initialized_publisher();
  if (rcl_publisher_init(
          &r->image, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, CompressedImage),
          r->topic, &o))
    return false;
  if (rcl_publisher_init(
          &r->info, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, CameraInfo),
          r->info_topic, &o)) {
    if (rcl_publisher_fini(&r->image, &node))
      rcutils_reset_error();
    return false;
  }
  return true;
}
static void *worker(void *arg) {
  Route *r = arg;
  for (;;) {
    pthread_rwlock_rdlock(&positions);
    generation = r->revision;
    bool assigned = r->binding[0];
    pthread_rwlock_unlock(&positions);
    if (!assigned) {
      usleep(250000);
      continue;
    }
    char id[128] = {0};
    double lens[4] = {0};
    if (!resolve(r, id, lens)) {
      usleep(400000);
      continue;
    }
    pthread_mutex_lock(&graph);
    bool ok = init_route(r);
    pthread_mutex_unlock(&graph);
    if (!ok) {
      sleep(1);
      continue;
    }
    int wait = 0;
    for (;;) {
      pthread_rwlock_rdlock(&positions);
      bool stale = generation != r->revision;
      pthread_rwlock_unlock(&positions);
      if (stale)
        break;
      int d = demand(r);
      if (d < 0)
        break;
      if (d) {
        stream(r, id, lens);
        break;
      }
      usleep(40000);
      if (++wait == 25) {
        char current[128] = {0};
        double next[4] = {0};
        if (!resolve(r, current, next) || strcmp(id, current) ||
            memcmp(next, lens, sizeof next))
          break;
        wait = 0;
      }
    }
    pthread_mutex_lock(&graph);
    if (rcl_publisher_fini(&r->image, &node))
      rcutils_reset_error();
    if (rcl_publisher_fini(&r->info, &node))
      rcutils_reset_error();
    pthread_mutex_unlock(&graph);
    usleep(250000);
  }
  return NULL;
}
static bool configure(Json *plan, Json *slots) {
  if (!plan || !slots || !str(plan, "schema"))
    return false;
  bool v3 = !strcmp(str(plan, "schema"), "shareio-rectified-v3");
  view = v3 || !strcmp(str(plan, "schema"), "shareio-rectified-v2");
  if (!view && strcmp(str(plan, "schema"), "shareio-rectified-v1"))
    return false;
  if (view &&
      (!str(plan, "runtime") || strcmp(str(plan, "runtime"), "shareio")))
    return false;
  Json *list = get(plan, "streams");
  if (!json_object_is_type(list, json_type_array) ||
      !json_object_is_type(slots, json_type_object))
    return false;
  count = json_object_array_length(list);
  if (count < 1 || count > 4 || json_object_object_length(slots) > count)
    return false;
  yuv = str(plan, "format") && !strcmp(str(plan, "format"), "ycbcr");
  for (int i = 0; i < count; i++) {
    Route *r = routes + i;
    Json *p = json_object_array_get_idx(list, i);
    r->width = view ? json_object_get_int(get(p, "width")) : 640;
    r->height = view ? json_object_get_int(get(p, "height")) : 480;
    r->fallback = json_object_get_boolean(get(p, "fallback_native"));
    r->crop = json_object_get_boolean(get(p, "center_crop"));
    r->angle = json_object_get_double(get(p, "horizontal_deg"));
    r->stereo = json_object_get_boolean(get(p, "stereo"));
    if (r->stereo && (!v3 || !r->width || !r->height || r->angle || r->crop || r->fallback)) return false;
    r->use_nv =
        !view || (str(p, "encoder") && !strcmp(str(p, "encoder"), "auto"));
    if (view &&
        (!yuv || ((r->width || r->height) &&
                  (r->width < 160 || r->height < 120 || r->width > 1280 ||
                   r->height > 720 || r->width % 2 || r->height % 2))))
      return false;
    r->role = str(p, "role");
    r->topic = str(p, "topic");
    r->quality = json_object_get_int(get(p, "quality"));
    r->rate = json_object_get_int(get(p, "hz"));
    if (!r->role || !*r->role || strlen(r->role) > 64 ||
        strspn(r->role, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ01"
                        "23456789_") != strlen(r->role) ||
        !r->topic || r->quality < 1 || r->quality > 95 || r->rate < 1 ||
        r->rate > 30)
      return false;
    char expected[160];
    snprintf(expected, sizeof expected,
             "/sensors/camera/%s/rgb/image_rect/compressed", r->role);
    if (strcmp(expected, r->topic))
      return false;
    const char *key = str(slots, r->role);
    if (key) {
      if (strlen(key) >= sizeof r->binding ||
          (strncmp(key, "port:/sys/devices/", 18) && strncmp(key, "id:", 3)))
        return false;
      strcpy(r->binding, key);
    }
    for (int j = 0; j < i; j++)
      if ((key && !strcmp(routes[j].binding, key)) ||
          !strcmp(routes[j].role, r->role))
        return false;
    snprintf(r->frame, sizeof r->frame, r->stereo ? "%s_rectified_optical_frame" : "%s_color_optical_frame", r->role);
    snprintf(r->info_topic, sizeof r->info_topic,
             "/sensors/camera/%s/rgb/camera_info", r->role);
  }
  return true;
}
#ifdef HARD_CAMERA_POSITIONS
#include "camera_positions.h"
#endif
// A private camera container owns its inventory process, including on bridge
// exit.
static void child_exit(int signum) {
  (void)signum;
  if (waitpid(-1, NULL, WNOHANG) > 0)
    _exit(6);
}
static int start_inventory(void) {
  pid_t owner = getpid();
  struct sigaction handler = {.sa_handler = child_exit,
                              .sa_flags = SA_NOCLDSTOP | SA_RESTART};
  if (sigaction(SIGCHLD, &handler, NULL))
    return -1;
  pid_t child = fork();
  if (!child) {
    if (prctl(PR_SET_PDEATHSIG, SIGTERM) || getppid() != owner)
      _exit(1);
    execl("/preview/shareio", "shareio", "serve", "--cameras-only",
          (char *)NULL);
    _exit(127);
  }
  return child < 0 ? -1 : 0;
}
int main(void) {
  const char *file = "/bundle/spec/.camera/slots.json";
#ifdef HARD_CAMERA_POSITIONS
  if (!access(SLOTS_FILE, F_OK))
    file = SLOTS_FILE;
#endif
  Json *slots = json_object_from_file(file);
  if (!slots && access(file, F_OK) && errno == ENOENT)
    slots = json_object_new_object();
  if (!configure(json_object_from_file("/preview/plan.json"), slots)) {
    fprintf(stderr, "invalid camera bindings\n");
    return 2;
  }
  if (view && start_inventory())
    return 6;
  rcl_allocator_t alloc = rcl_get_default_allocator();
  rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
  rcl_context_t context = rcl_get_zero_initialized_context();
  if (rcl_init_options_init(&opts, alloc) || rcl_init(0, NULL, &opts, &context))
    return 3;
  node = rcl_get_zero_initialized_node();
  rcl_node_options_t no = rcl_node_get_default_options();
  no.enable_rosout = false;
  if (rcl_node_init(&node, "hard_cameras", "/", &context, &no))
    return 4;
  init_camera_encoder();
  pthread_t threads[4];
  for (int i = 0; i < count; i++)
    if (pthread_create(threads + i, NULL, worker, routes + i))
      return 5;
#ifdef HARD_CAMERA_POSITIONS
  if (getenv("HARD_CAMERA_POSITIONS"))
    position_service();
#endif
  for (int i = 0; i < count; i++)
    pthread_join(threads[i], NULL);
  return 0;
}
