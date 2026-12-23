// Renders a tag36h11 tag into a synthetic frontal camera image, runs it through
// the plugin API and checks the decoded id and pose. Also checks that struct
// layouts match the C# interop definitions in Unity/Runtime/Interop/Types.cs.

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "UnityAprilTags.h"

#include <apriltag.h>
#include <tag36h11.h>

#define CHECK_OFFSET(type, field, off) \
  _Static_assert(offsetof(type, field) == (off), #type "." #field " offset mismatch with C#")

CHECK_OFFSET(UnityAprilTags_DetectionParams, decode_sharpening, 0x10);
CHECK_OFFSET(UnityAprilTags_DetectionParams, image_width, 0x18);
CHECK_OFFSET(UnityAprilTags_DetectionParams, image_data, 0x28);
CHECK_OFFSET(UnityAprilTags_DetectionParams, tag_size, 0x30);
CHECK_OFFSET(UnityAprilTags_DetectionParams, camera_cy, 0x50);
CHECK_OFFSET(UnityAprilTags_DetectionParams, debug, 0x58);
CHECK_OFFSET(UnityAprilTags_DetectionParams, flip_y, 0x5C);
CHECK_OFFSET(UnityAprilTags_DetectionParams, linearize, 0x60);
_Static_assert(sizeof(UnityAprilTags_DetectionParams) == 0x68, "DetectionParams size");
CHECK_OFFSET(UnityAprilTags_Detection, decision_margin, 0x08);
CHECK_OFFSET(UnityAprilTags_Detection, image_pos, 0x10);
CHECK_OFFSET(UnityAprilTags_Detection, corner_3, 0x50);
CHECK_OFFSET(UnityAprilTags_Detection, rotation, 0x60);
CHECK_OFFSET(UnityAprilTags_Detection, translation, 0xA8);
CHECK_OFFSET(UnityAprilTags_Detection, error, 0xC0);
CHECK_OFFSET(UnityAprilTags_Detection, alt_rotation, 0xC8);
CHECK_OFFSET(UnityAprilTags_Detection, alt_translation, 0x110);
CHECK_OFFSET(UnityAprilTags_Detection, alt_error, 0x128);
_Static_assert(sizeof(UnityAprilTags_Detection) == 0x130, "Detection size");

enum { W = 640, H = 480, SCALE = 20, TAG_ID = 7 };

static int failures = 0;
#define EXPECT(cond, ...)               \
  do {                                  \
    if (!(cond)) {                      \
      fprintf(stderr, "FAIL: " __VA_ARGS__); \
      fprintf(stderr, "\n");            \
      failures++;                       \
    }                                   \
  } while (0)

int main(void) {
  // Render the tag (including its white border) at SCALE px per cell,
  // centered in a mid-gray image.
  apriltag_family_t* tf = tag36h11_create();
  image_u8_t* tag = apriltag_to_image(tf, TAG_ID);
  const int border_cells = tf->width_at_border;
  tag36h11_destroy(tf);

  uint8_t* pixels = malloc(W * H);
  memset(pixels, 128, W * H);
  const int size = tag->width * SCALE;
  const int x0 = (W - size) / 2, y0 = (H - size) / 2;
  for (int y = 0; y < size; y++) {
    for (int x = 0; x < size; x++) {
      pixels[(y0 + y) * W + (x0 + x)] = tag->buf[(y / SCALE) * tag->stride + (x / SCALE)];
    }
  }
  image_u8_destroy(tag);

  // Black-border edge in pixels; pick the physical size so the tag is 0.5 m away.
  const double f = 500.0;
  const double border_px = border_cells * SCALE;
  const double tag_size = 0.16;
  const double expected_z = f * tag_size / border_px;

  UnityAprilTags_Context* ctx = UnityAprilTags_Create(UNITY_APRILTAGS_TAG36H11);
  EXPECT(ctx != NULL, "create returned NULL");
  EXPECT(UnityAprilTags_GetApiVersion() == UNITY_APRILTAGS_API_VERSION, "api version");
  EXPECT(UnityAprilTags_Create(-1) == NULL, "create accepted family -1");
  EXPECT(UnityAprilTags_Create(UNITY_APRILTAGS_FAMILY_COUNT) == NULL, "create accepted out-of-range family");
  if (!ctx) return 1;

  UnityAprilTags_DetectionParams params = {
      .nthreads = 1,
      .refine_edges = 1,
      .quad_decimate = 2.0f,
      .quad_sigma = 0.0f,
      .decode_sharpening = 0.25,
      .image_width = W,
      .image_height = H,
      .image_stride = W,
      .image_data = pixels,
      .tag_size = tag_size,
      .camera_fx = f,
      .camera_fy = f,
      .camera_cx = W / 2.0,
      .camera_cy = H / 2.0,
  };
  UnityAprilTags_Detection dets[4];
  int n = UnityAprilTags_DetectWithPose(ctx, &params, dets, 4);
  EXPECT(n == 1, "expected 1 detection, got %d", n);

  if (n >= 1) {
    const UnityAprilTags_Detection* d = &dets[0];
    printf("id=%d hamming=%d margin=%.1f center=(%.2f, %.2f)\n", d->id, d->hamming_distance,
           d->decision_margin, d->image_pos.x, d->image_pos.y);
    printf("t=(%.4f, %.4f, %.4f) err=%.2e\n", d->translation.x, d->translation.y,
           d->translation.z, d->error);
    printf("R=[%.3f %.3f %.3f; %.3f %.3f %.3f; %.3f %.3f %.3f]\n", d->rotation.a.x,
           d->rotation.a.y, d->rotation.a.z, d->rotation.b.x, d->rotation.b.y, d->rotation.b.z,
           d->rotation.c.x, d->rotation.c.y, d->rotation.c.z);

    EXPECT(d->id == TAG_ID, "id %d != %d", d->id, TAG_ID);
    EXPECT(d->hamming_distance == 0, "hamming %d", d->hamming_distance);
    EXPECT(fabs(d->image_pos.x - W / 2.0) < 1.5 && fabs(d->image_pos.y - H / 2.0) < 1.5,
           "center off");
    EXPECT(fabs(d->translation.z - expected_z) < 0.01, "z %.4f != %.4f", d->translation.z,
           expected_z);
    EXPECT(fabs(d->translation.x) < 0.01 && fabs(d->translation.y) < 0.01, "x/y off-center");
    // Frontal tag: rotation is identity in apriltag's camera convention.
    EXPECT(fabs(d->rotation.a.x - 1) < 0.02 && fabs(d->rotation.b.y - 1) < 0.02 &&
               fabs(d->rotation.c.z - 1) < 0.02,
           "rotation is not ~identity");
  }

  // Truncation to max_detections and argument checks.
  EXPECT(UnityAprilTags_DetectWithPose(ctx, &params, dets, 0) == 0, "max_detections=0");
  EXPECT(UnityAprilTags_DetectWithPose(NULL, &params, dets, 4) == 0, "null ctx");

  UnityAprilTags_Destroy(ctx);
  UnityAprilTags_Destroy(NULL);
  free(pixels);

  if (failures) {
    fprintf(stderr, "%d check(s) failed\n", failures);
    return 1;
  }
  printf("OK\n");
  return 0;
}
