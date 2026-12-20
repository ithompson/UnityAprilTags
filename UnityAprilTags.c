// UnityAprilTags.c : Native side of the Unity AprilTags plugin.
//
// Originally reimplemented from the exported API and disassembly of the
// UnityAprilTags.dll from February 2025 after its source was lost. API version 2
// adds bottom-up images (flip_y), the alternate pose solution, optional pose
// estimation, sorted results and an API version query.

#include "UnityAprilTags.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <apriltag.h>
#include <apriltag_pose.h>
#include <common/matd.h>
#include <tag16h5.h>
#include <tag25h9.h>
#include <tag36h10.h>
#include <tag36h11.h>
#include <tagCircle21h7.h>
#include <tagCircle49h12.h>
#include <tagCustom48h12.h>
#include <tagStandard41h12.h>
#include <tagStandard52h13.h>

// Bits of error correction to allow when adding the family. The original
// plugin used 2.
#define UNITY_APRILTAGS_MAX_HAMMING 2

// apriltag rejects anything smaller (newer versions check this themselves).
#define UNITY_APRILTAGS_MIN_IMAGE_SIZE 8

struct UnityAprilTags_Context {
  apriltag_detector_t* detector;
  int32_t family_idx;
  apriltag_family_t* family;

  // Scratch copies for flip_y and linearize, reused across calls.
  uint8_t* flip_buf;
  size_t flip_buf_size;
  uint8_t* linear_buf;
  size_t linear_buf_size;

  uint8_t linear_lut[256];
};

typedef struct {
  apriltag_family_t* (*create)(void);
  void (*destroy)(apriltag_family_t*);
} family_ops_t;

static const family_ops_t FAMILY_OPS[UNITY_APRILTAGS_FAMILY_COUNT] = {
    [UNITY_APRILTAGS_TAG16H5] = {tag16h5_create, tag16h5_destroy},
    [UNITY_APRILTAGS_TAG25H9] = {tag25h9_create, tag25h9_destroy},
    [UNITY_APRILTAGS_TAG36H10] = {tag36h10_create, tag36h10_destroy},
    [UNITY_APRILTAGS_TAG36H11] = {tag36h11_create, tag36h11_destroy},
    [UNITY_APRILTAGS_TAGCIRCLE21H7] = {tagCircle21h7_create, tagCircle21h7_destroy},
    [UNITY_APRILTAGS_TAGCIRCLE49H12] = {tagCircle49h12_create, tagCircle49h12_destroy},
    [UNITY_APRILTAGS_TAGCUSTOM48H12] = {tagCustom48h12_create, tagCustom48h12_destroy},
    [UNITY_APRILTAGS_TAGSTANDARD41H12] = {tagStandard41h12_create, tagStandard41h12_destroy},
    [UNITY_APRILTAGS_TAGSTANDARD52H13] = {tagStandard52h13_create, tagStandard52h13_destroy},
};

static int family_idx_valid(int32_t family_idx) {
  return family_idx >= 0 && family_idx < UNITY_APRILTAGS_FAMILY_COUNT;
}

UNITY_APRILTAGS_API UnityAprilTags_Context* UnityAprilTags_Create(int32_t family_idx) {
  UnityAprilTags_Context* ctx = calloc(1, sizeof(*ctx));
  if (!ctx) {
    return NULL;
  }
  ctx->family_idx = family_idx;
  ctx->detector = apriltag_detector_create();
  ctx->family = family_idx_valid(family_idx) ? FAMILY_OPS[family_idx].create() : NULL;

  if (!ctx->detector || !ctx->family) {
    UnityAprilTags_Destroy(ctx);
    return NULL;
  }

  apriltag_detector_add_family_bits(ctx->detector, ctx->family, UNITY_APRILTAGS_MAX_HAMMING);

  // sRGB decode; Rec.709/ARKit luma uses a near-identical curve.
  for (int i = 0; i < 256; i++) {
    double v = i / 255.0;
    double l = v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4);
    ctx->linear_lut[i] = (uint8_t)(l * 255.0 + 0.5);
  }
  return ctx;
}

UNITY_APRILTAGS_API void UnityAprilTags_Destroy(UnityAprilTags_Context* ctx) {
  if (!ctx) {
    return;
  }
  if (ctx->detector) {
    apriltag_detector_destroy(ctx->detector);
  }
  if (ctx->family && family_idx_valid(ctx->family_idx)) {
    FAMILY_OPS[ctx->family_idx].destroy(ctx->family);
  }
  free(ctx->flip_buf);
  free(ctx->linear_buf);
  free(ctx);
}

UNITY_APRILTAGS_API int32_t UnityAprilTags_GetApiVersion(void) {
  return UNITY_APRILTAGS_API_VERSION;
}

static void copy_pose(UnityAprilTags_Mat3x3d* dst_r, UnityAprilTags_Vec3d* dst_t,
                      const apriltag_pose_t* pose) {
  UnityAprilTags_Vec3d* rows[3] = {&dst_r->a, &dst_r->b, &dst_r->c};
  for (unsigned row = 0; row < 3; row++) {
    rows[row]->x = MATD_EL(pose->R, row, 0);
    rows[row]->y = MATD_EL(pose->R, row, 1);
    rows[row]->z = MATD_EL(pose->R, row, 2);
  }
  dst_t->x = MATD_EL(pose->t, 0, 0);
  dst_t->y = MATD_EL(pose->t, 1, 0);
  dst_t->z = MATD_EL(pose->t, 2, 0);
}

// Both pose solutions; the better one goes in rotation/translation/error.
static void estimate_pose(const UnityAprilTags_DetectionParams* params,
                          apriltag_detection_t* det, UnityAprilTags_Detection* out) {
  apriltag_detection_info_t info = {
      .det = det,
      .tagsize = params->tag_size,
      .fx = params->camera_fx,
      .fy = params->camera_fy,
      .cx = params->camera_cx,
      .cy = params->camera_cy,
  };
  double err1 = HUGE_VAL, err2 = HUGE_VAL;
  apriltag_pose_t pose1 = {0}, pose2 = {0};
  estimate_tag_pose_orthogonal_iteration(&info, &err1, &pose1, &err2, &pose2, 50);
  if (!pose2.R) {
    // apriltag leaves t unset when there is no second solution.
    pose2.t = NULL;
    err2 = HUGE_VAL;
  }

  const apriltag_pose_t* best = &pose1;
  const apriltag_pose_t* alt = &pose2;
  double best_err = err1, alt_err = err2;
  if (pose2.R && err2 < err1) {
    best = &pose2;
    alt = &pose1;
    best_err = err2;
    alt_err = err1;
  }

  out->error = best_err;
  out->alt_error = alt_err;
  if (best->R && best->t) {
    copy_pose(&out->rotation, &out->translation, best);
  }
  if (alt->R && alt->t) {
    copy_pose(&out->alt_rotation, &out->alt_translation, alt);
  } else {
    out->alt_error = HUGE_VAL;
  }

  matd_destroy(pose1.R);
  matd_destroy(pose1.t);
  matd_destroy(pose2.R);
  matd_destroy(pose2.t);
}

static int compare_by_id(const void* a, const void* b) {
  const apriltag_detection_t* da = *(apriltag_detection_t* const*)a;
  const apriltag_detection_t* db = *(apriltag_detection_t* const*)b;
  if (da->id != db->id) {
    return da->id < db->id ? -1 : 1;
  }
  // Same id twice (e.g. a duplicate tag): stronger decode first.
  return da->decision_margin > db->decision_margin ? -1 : (da->decision_margin < db->decision_margin);
}

static int ensure_buffer(uint8_t** buf, size_t* buf_size, size_t size) {
  if (*buf_size < size) {
    uint8_t* grown = realloc(*buf, size);
    if (!grown) {
      return 0;
    }
    *buf = grown;
    *buf_size = size;
  }
  return 1;
}

// Sets *image to params' pixels (copied and flipped into ctx's scratch buffer
// when flip_y is set) and, when linearize is set, *linear to a linear-light
// copy for edge refinement. Returns 0 if the image is unusable.
static int prepare_images(UnityAprilTags_Context* ctx, const UnityAprilTags_DetectionParams* params,
                          image_u8_t* image, image_u8_t* linear) {
  const int32_t w = params->image_width, h = params->image_height, stride = params->image_stride;
  if (w < UNITY_APRILTAGS_MIN_IMAGE_SIZE || h < UNITY_APRILTAGS_MIN_IMAGE_SIZE || stride < w) {
    return 0;
  }

  const uint8_t* rows = params->image_data;
  int32_t row_stride = stride;
  if (params->flip_y) {
    if (!ensure_buffer(&ctx->flip_buf, &ctx->flip_buf_size, (size_t)w * h)) {
      return 0;
    }
    for (int32_t y = 0; y < h; y++) {
      memcpy(ctx->flip_buf + (size_t)y * w, params->image_data + (size_t)(h - 1 - y) * stride, w);
    }
    rows = ctx->flip_buf;
    row_stride = w;
  }
  image_u8_t original = {.width = w, .height = h, .stride = row_stride, .buf = (uint8_t*)rows};
  memcpy(image, &original, sizeof(original));

  if (params->linearize) {
    if (!ensure_buffer(&ctx->linear_buf, &ctx->linear_buf_size, (size_t)w * h)) {
      return 0;
    }
    for (int32_t y = 0; y < h; y++) {
      const uint8_t* src = rows + (size_t)y * row_stride;
      uint8_t* dst = ctx->linear_buf + (size_t)y * w;
      for (int32_t x = 0; x < w; x++) {
        dst[x] = ctx->linear_lut[src[x]];
      }
    }
    image_u8_t lin = {.width = w, .height = h, .stride = w, .buf = ctx->linear_buf};
    memcpy(linear, &lin, sizeof(lin));
  }
  return 1;
}

UNITY_APRILTAGS_API int32_t UnityAprilTags_DetectWithPose(
    UnityAprilTags_Context* ctx, const UnityAprilTags_DetectionParams* params,
    UnityAprilTags_Detection* detections, int32_t max_detections) {
  if (!ctx || !ctx->detector || !params || !params->image_data || max_detections <= 0 ||
      !detections) {
    return 0;
  }

  apriltag_detector_t* td = ctx->detector;
  td->nthreads = params->nthreads > 0 ? (int)params->nthreads : 1;
  td->quad_decimate = params->quad_decimate >= 1.0f ? params->quad_decimate : 1.0f;
  td->quad_sigma = params->quad_sigma;
  td->refine_edges = params->refine_edges != 0;
  td->decode_sharpening = params->decode_sharpening;
  td->debug = params->debug != 0;

  image_u8_t image, linear;
  if (!prepare_images(ctx, params, &image, &linear)) {
    return 0;
  }

  td->refine_edges_image = params->linearize ? &linear : NULL;
  zarray_t* found = apriltag_detector_detect(td, &image);
  td->refine_edges_image = NULL;
  if (!found) {
    return 0;
  }
  zarray_sort(found, compare_by_id);

  int count = zarray_size(found);
  if (count > max_detections) {
    count = max_detections;
  }

  const int want_pose = params->tag_size > 0 && params->camera_fx > 0 && params->camera_fy > 0;
  for (int i = 0; i < count; i++) {
    apriltag_detection_t* det;
    zarray_get(found, i, &det);

    UnityAprilTags_Detection* out = &detections[i];
    memset(out, 0, sizeof(*out));
    out->id = det->id;
    out->hamming_distance = det->hamming;
    out->decision_margin = det->decision_margin;
    out->image_pos.x = det->c[0];
    out->image_pos.y = det->c[1];
    UnityAprilTags_Vec2d* corners[4] = {&out->corner_0, &out->corner_1, &out->corner_2,
                                        &out->corner_3};
    for (int k = 0; k < 4; k++) {
      corners[k]->x = det->p[k][0];
      corners[k]->y = det->p[k][1];
    }

    if (want_pose) {
      estimate_pose(params, det, out);
    } else {
      out->error = HUGE_VAL;
      out->alt_error = HUGE_VAL;
    }
  }

  apriltag_detections_destroy(found);
  return count;
}
