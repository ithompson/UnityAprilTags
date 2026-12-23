// Renders tag36h11 tags at known poses with a pinhole camera (iPad-sized
// 1920x1440 image, anti-aliased, with noise), runs them through the plugin and
// checks ids, corners and poses against ground truth. This pins down the pixel
// and pose conventions the Unity side relies on:
//   - pixel (0,0) is the top-left corner of the first pixel, so the principal
//     point of a centred camera is (width/2, height/2)
//   - camera frame x right, y down, z forward; tag frame x right, y down as
//     printed, z into the tag
//   - flip_y = bottom-up input gives the same results as top-down input
//   - linearize removes the edge bias of gamma-encoded images: pixels are
//     blended in linear light and then sRGB encoded, like a camera or a Unity
//     render, which without linearize makes tags look ~0.3 px small.
//
// With --bench N it instead times N detections per configuration.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "UnityAprilTags.h"

#include <apriltag.h>
#include <tag36h11.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

enum { W = 1920, H = 1440, SS = 3 };
static const double F = 1500.0;  // focal length in pixels, close to an iPad ARKit frame
static const double TAG_SIZE = 0.1651;

typedef struct {
  int id;
  double R[3][3];  // tag -> camera
  double t[3];     // tag centre in camera frame, metres
  double max_t_err_frac;  // allowed |t error| as a fraction of distance
  double max_r_err_deg;
} tag_pose_t;

static void rot_from_ypr(double yaw, double pitch, double roll, double R[3][3]) {
  // R = Ry(yaw) * Rx(pitch) * Rz(roll), degrees, in the camera frame.
  double y = yaw * M_PI / 180, p = pitch * M_PI / 180, r = roll * M_PI / 180;
  double Ry[3][3] = {{cos(y), 0, sin(y)}, {0, 1, 0}, {-sin(y), 0, cos(y)}};
  double Rx[3][3] = {{1, 0, 0}, {0, cos(p), -sin(p)}, {0, sin(p), cos(p)}};
  double Rz[3][3] = {{cos(r), -sin(r), 0}, {sin(r), cos(r), 0}, {0, 0, 1}};
  double T[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      T[i][j] = 0;
      for (int k = 0; k < 3; k++) T[i][j] += Rx[i][k] * Rz[k][j];
    }
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      R[i][j] = 0;
      for (int k = 0; k < 3; k++) R[i][j] += Ry[i][k] * T[k][j];
    }
}

static void project(const double p[3], double uv[2]) {
  uv[0] = F * p[0] / p[2] + W / 2.0;
  uv[1] = F * p[1] / p[2] + H / 2.0;
}

static double srgb_decode(double v) {
  v /= 255;
  return v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4);
}
static double srgb_encode(double l) {
  double v = l <= 0.0031308 ? 12.92 * l : 1.055 * pow(l, 1 / 2.4) - 0.055;
  return v * 255;
}

static void tag_point(const tag_pose_t* tp, double x, double y, double out[3]) {
  for (int i = 0; i < 3; i++) out[i] = tp->R[i][0] * x + tp->R[i][1] * y + tp->t[i];
}

// Draws one tag (with its white border) into img using SSxSS supersampling.
static void render_tag(uint8_t* img, const tag_pose_t* tp, const image_u8_t* tagimg,
                       int border_cells) {
  const double cell = TAG_SIZE / border_cells;
  const double half_total = tagimg->width * cell / 2;

  double umin = W, umax = 0, vmin = H, vmax = 0;
  for (int k = 0; k < 4; k++) {
    double p[3], uv[2];
    tag_point(tp, (k & 1) ? half_total : -half_total, (k & 2) ? half_total : -half_total, p);
    project(p, uv);
    if (uv[0] < umin) umin = uv[0];
    if (uv[0] > umax) umax = uv[0];
    if (uv[1] < vmin) vmin = uv[1];
    if (uv[1] > vmax) vmax = uv[1];
  }
  int u0 = (int)floor(umin) - 1, u1 = (int)ceil(umax) + 1;
  int v0 = (int)floor(vmin) - 1, v1 = (int)ceil(vmax) + 1;
  if (u0 < 0) u0 = 0;
  if (v0 < 0) v0 = 0;
  if (u1 > W) u1 = W;
  if (v1 > H) v1 = H;

  const double n[3] = {tp->R[0][2], tp->R[1][2], tp->R[2][2]};
  const double nt = n[0] * tp->t[0] + n[1] * tp->t[1] + n[2] * tp->t[2];
  for (int v = v0; v < v1; v++) {
    for (int u = u0; u < u1; u++) {
      double sum = 0;  // linear light
      int hits = 0;
      for (int sy = 0; sy < SS; sy++) {
        for (int sx = 0; sx < SS; sx++) {
          // Pixel (u, v) covers [u, u+1) x [v, v+1).
          double d[3] = {(u + (sx + 0.5) / SS - W / 2.0) / F, (v + (sy + 0.5) / SS - H / 2.0) / F, 1};
          double s = nt / (n[0] * d[0] + n[1] * d[1] + n[2] * d[2]);
          double q[3] = {s * d[0] - tp->t[0], s * d[1] - tp->t[1], s * d[2] - tp->t[2]};
          double x = tp->R[0][0] * q[0] + tp->R[1][0] * q[1] + tp->R[2][0] * q[2];
          double y = tp->R[0][1] * q[0] + tp->R[1][1] * q[1] + tp->R[2][1] * q[2];
          int cx = (int)floor((x + half_total) / cell);
          int cy = (int)floor((y + half_total) / cell);
          if (cx < 0 || cy < 0 || cx >= tagimg->width || cy >= tagimg->height) continue;
          // Printed black/white are not 0/255 under real lighting.
          sum += srgb_decode(tagimg->buf[cy * tagimg->stride + cx] ? 220 : 25);
          hits++;
        }
      }
      if (hits) {
        double bg = srgb_decode(img[v * W + u]);
        img[v * W + u] = (uint8_t)lround(srgb_encode((sum + bg * (SS * SS - hits)) / (SS * SS)));
      }
    }
  }
}

static uint32_t rng = 12345;
static double frand(void) {
  rng = rng * 1664525u + 1013904223u;
  return (rng >> 8) / 16777216.0;
}

static uint8_t* render_scene(const tag_pose_t* tags, int ntags) {
  uint8_t* img = malloc(W * H);
  // Low-frequency background gradient.
  for (int v = 0; v < H; v++)
    for (int u = 0; u < W; u++) img[v * W + u] = (uint8_t)(90 + 50 * u / W + 30 * v / H);

  apriltag_family_t* tf = tag36h11_create();
  for (int i = 0; i < ntags; i++) {
    image_u8_t* tagimg = apriltag_to_image(tf, tags[i].id);
    render_tag(img, &tags[i], tagimg, tf->width_at_border);
    image_u8_destroy(tagimg);
  }
  tag36h11_destroy(tf);

  for (int i = 0; i < W * H; i++) {
    double n = (frand() + frand() + frand() - 1.5) * 6;  // ~N(0, 3)
    int v = (int)lround(img[i] + n);
    img[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
  }
  return img;
}

static int failures = 0;
#define EXPECT(cond, ...)                    \
  do {                                       \
    if (!(cond)) {                           \
      fprintf(stderr, "FAIL: " __VA_ARGS__); \
      fprintf(stderr, "\n");                 \
      failures++;                            \
    }                                        \
  } while (0)

static double rot_err_deg(const UnityAprilTags_Mat3x3d* est, const double R[3][3]) {
  const UnityAprilTags_Vec3d* rows[3] = {&est->a, &est->b, &est->c};
  // trace(est^T R)
  double tr = 0;
  for (int i = 0; i < 3; i++) {
    tr += rows[i]->x * R[i][0] + rows[i]->y * R[i][1] + rows[i]->z * R[i][2];
  }
  double c = (tr - 1) / 2;
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  return acos(c) * 180 / M_PI;
}

static UnityAprilTags_DetectionParams make_params(uint8_t* img) {
  UnityAprilTags_DetectionParams p = {
      .nthreads = 1,
      .refine_edges = 1,
      .quad_decimate = 2.0f,
      .quad_sigma = 0.0f,
      .decode_sharpening = 0.25,
      .image_width = W,
      .image_height = H,
      .image_stride = W,
      .image_data = img,
      .tag_size = TAG_SIZE,
      .camera_fx = F,
      .camera_fy = F,
      .camera_cx = W / 2.0,
      .camera_cy = H / 2.0,
      .linearize = 1,
  };
  return p;
}

static double now_ms(void) {
  struct timespec ts;
  timespec_get(&ts, TIME_UTC);
  return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

int main(int argc, char** argv) {
  tag_pose_t tags[] = {
      // id, R, t, max t err (fraction of distance), max rot err (deg)
      {1, {{0}}, {-0.55, -0.30, 1.5}, 0.01, 2.0},   // near frontal: rotation is weakly observed
      {7, {{0}}, {0.45, -0.25, 2.5}, 0.01, 2.0},
      {14, {{0}}, {-0.9, 0.35, 3.5}, 0.01, 2.5},
      {22, {{0}}, {0.9, 0.45, 4.0}, 0.015, 3.0},
      {31, {{0}}, {0.0, 0.15, 6.0}, 0.02, 5.0},     // ~40 px wide
      // Face-on tags seen from slightly above: apriltag's own solver used to
      // land in the wrong minimum here without reporting an alternate.
      {3, {{0}}, {-0.4, 0.0, 2.5}, 0.01, 1.0},
      {25, {{0}}, {0.6, -0.5, 7.0}, 0.02, 3.0},
  };
  rot_from_ypr(5, -5, 0, tags[0].R);
  rot_from_ypr(-40, 10, 15, tags[1].R);
  rot_from_ypr(55, 0, -30, tags[2].R);
  rot_from_ypr(-25, 35, 170, tags[3].R);
  rot_from_ypr(20, -10, 5, tags[4].R);
  rot_from_ypr(0, -8.5, 0, tags[5].R);
  rot_from_ypr(0, -8.5, 0, tags[6].R);
  const int ntags = sizeof(tags) / sizeof(tags[0]);

  uint8_t* img = render_scene(tags, ntags);
  UnityAprilTags_Context* ctx = UnityAprilTags_Create(UNITY_APRILTAGS_TAG36H11);
  if (!ctx) {
    fprintf(stderr, "create failed\n");
    return 1;
  }

  if (argc >= 3 && strcmp(argv[1], "--bench") == 0) {
    int iters = atoi(argv[2]);
    const float decimates[] = {1.0f, 2.0f, 3.0f};
    const unsigned threads[] = {1, 2, 4};
    for (size_t d = 0; d < sizeof(decimates) / sizeof(*decimates); d++) {
      for (size_t t = 0; t < sizeof(threads) / sizeof(*threads); t++) {
        UnityAprilTags_DetectionParams p = make_params(img);
        p.quad_decimate = decimates[d];
        p.nthreads = threads[t];
        UnityAprilTags_Detection dets[16];
        int n = UnityAprilTags_DetectWithPose(ctx, &p, dets, 16);  // warm up
        double t0 = now_ms();
        for (int i = 0; i < iters; i++) n = UnityAprilTags_DetectWithPose(ctx, &p, dets, 16);
        double ms = (now_ms() - t0) / iters;
        printf("decimate %.0f threads %u: %6.1f ms/frame, %d tags\n", decimates[d], threads[t], ms, n);
      }
    }
    UnityAprilTags_Destroy(ctx);
    free(img);
    return 0;
  }

  if (argc >= 3 && strcmp(argv[1], "--pgm") == 0) {
    FILE* f = fopen(argv[2], "wb");
    fprintf(f, "P5\n%d %d\n255\n", W, H);
    fwrite(img, 1, W * H, f);
    fclose(f);
  }

  UnityAprilTags_DetectionParams params = make_params(img);
  UnityAprilTags_Detection dets[16];
  int n = UnityAprilTags_DetectWithPose(ctx, &params, dets, 16);
  EXPECT(n == ntags, "expected %d detections, got %d", ntags, n);

  for (int k = 1; k < n; k++) EXPECT(dets[k - 1].id <= dets[k].id, "results not sorted by id");

  for (int i = 0; i < ntags; i++) {
    const tag_pose_t* tp = &tags[i];
    const UnityAprilTags_Detection* d = NULL;
    for (int k = 0; k < n; k++)
      if (dets[k].id == tp->id) d = &dets[k];
    EXPECT(d != NULL, "tag %d not detected", tp->id);
    if (!d) continue;

    // Corners: bottom-left, bottom-right, top-right, top-left of the printed tag.
    const double h = TAG_SIZE / 2;
    const double obj[4][2] = {{-h, h}, {h, h}, {h, -h}, {-h, -h}};
    const UnityAprilTags_Vec2d* c[4] = {&d->corner_0, &d->corner_1, &d->corner_2, &d->corner_3};
    double max_corner_err = 0;
    for (int k = 0; k < 4; k++) {
      double p[3], uv[2];
      tag_point(tp, obj[k][0], obj[k][1], p);
      project(p, uv);
      double e = hypot(c[k]->x - uv[0], c[k]->y - uv[1]);
      if (e > max_corner_err) max_corner_err = e;
    }

    const double dist = sqrt(tp->t[0] * tp->t[0] + tp->t[1] * tp->t[1] + tp->t[2] * tp->t[2]);
    const double terr = sqrt(pow(d->translation.x - tp->t[0], 2) + pow(d->translation.y - tp->t[1], 2) +
                             pow(d->translation.z - tp->t[2], 2));
    const double rerr = rot_err_deg(&d->rotation, tp->R);
    printf("tag %2d at %.1f m: corner err %.2f px, t err %.1f mm, R err %.2f deg, margin %.0f, "
           "err %.2e alt %.2e\n",
           tp->id, dist, max_corner_err, terr * 1000, rerr, d->decision_margin, d->error, d->alt_error);
    EXPECT(max_corner_err < 0.5, "tag %d corner error %.2f px", tp->id, max_corner_err);
    EXPECT(terr < tp->max_t_err_frac * dist, "tag %d translation error %.1f mm", tp->id, terr * 1000);
    // A wrong orientation is acceptable only if it is reported as ambiguous.
    const double ambiguity = isinf(d->alt_error) ? 0 : d->error / d->alt_error;
    EXPECT(rerr < tp->max_r_err_deg || ambiguity > 0.5, "tag %d rotation error %.2f deg (ambiguity %.2f)",
           tp->id, rerr, ambiguity);
    EXPECT(d->error <= d->alt_error, "tag %d best pose has larger error than alt", tp->id);
  }

  // Without linearize the gamma-encoded edges bias every tag small (far).
  {
    UnityAprilTags_DetectionParams gp = make_params(img);
    gp.linearize = 0;
    UnityAprilTags_Detection gdets[16];
    int gn = UnityAprilTags_DetectWithPose(ctx, &gp, gdets, 16);
    double worst = 0;
    for (int k = 0; k < gn; k++)
      for (int i = 0; i < ntags; i++)
        if (tags[i].id == gdets[k].id) {
          double e = sqrt(pow(gdets[k].translation.x - tags[i].t[0], 2) + pow(gdets[k].translation.y - tags[i].t[1], 2) +
                          pow(gdets[k].translation.z - tags[i].t[2], 2));
          if (e > worst) worst = e;
        }
    printf("without linearize: worst t err %.1f mm (expected to be much larger)\n", worst * 1000);
  }

  // The same image stored bottom-up must give identical results with flip_y.
  uint8_t* flipped = malloc(W * H);
  for (int y = 0; y < H; y++) memcpy(flipped + y * W, img + (H - 1 - y) * W, W);
  UnityAprilTags_DetectionParams fp = make_params(flipped);
  fp.flip_y = 1;
  UnityAprilTags_Detection fdets[16];
  int fn = UnityAprilTags_DetectWithPose(ctx, &fp, fdets, 16);
  EXPECT(fn == n, "flip_y: %d detections vs %d", fn, n);
  for (int k = 0; k < fn && k < n; k++) {
    EXPECT(fdets[k].id == dets[k].id && fabs(fdets[k].corner_0.x - dets[k].corner_0.x) < 1e-9 &&
               fabs(fdets[k].translation.z - dets[k].translation.z) < 1e-9,
           "flip_y result %d differs", k);
  }
  free(flipped);

  // Multithreaded detection finds the same tags.
  params.nthreads = 4;
  int mn = UnityAprilTags_DetectWithPose(ctx, &params, dets, 16);
  EXPECT(mn == ntags, "4 threads: %d detections", mn);

  // tag_size 0 skips pose estimation.
  params.tag_size = 0;
  int pn = UnityAprilTags_DetectWithPose(ctx, &params, dets, 16);
  EXPECT(pn == ntags && isinf(dets[0].error) && dets[0].translation.z == 0,
         "tag_size 0 should skip pose");

  // Too-small and inconsistent images are rejected rather than crashing.
  params = make_params(img);
  params.image_width = 4;
  EXPECT(UnityAprilTags_DetectWithPose(ctx, &params, dets, 16) == 0, "4 px wide image");
  params = make_params(img);
  params.image_stride = W - 1;
  EXPECT(UnityAprilTags_DetectWithPose(ctx, &params, dets, 16) == 0, "stride < width");

  UnityAprilTags_Destroy(ctx);
  free(img);
  if (failures) {
    fprintf(stderr, "%d check(s) failed\n", failures);
    return 1;
  }
  printf("OK\n");
  return 0;
}
