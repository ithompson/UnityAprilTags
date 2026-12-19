// UnityAprilTags.c : Native side of the Unity AprilTags plugin.
//
// Reimplemented from the exported API and disassembly of the original
// UnityAprilTags.dll after its source was lost. Behavior matches the original
// except where noted (null checks, and freeing the pose matrices, which the
// original leaked on every detection).

#include "UnityAprilTags.h"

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

struct UnityAprilTags_Context {
  apriltag_detector_t* detector;
  int32_t family_idx;
  apriltag_family_t* family;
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
  free(ctx);
}

static void copy_row(UnityAprilTags_Vec3d* dst, const matd_t* m, unsigned row) {
  dst->x = MATD_EL(m, row, 0);
  dst->y = MATD_EL(m, row, 1);
  dst->z = MATD_EL(m, row, 2);
}

UNITY_APRILTAGS_API int32_t UnityAprilTags_DetectWithPose(
    UnityAprilTags_Context* ctx, const UnityAprilTags_DetectionParams* params,
    UnityAprilTags_Detection* detections, int32_t max_detections) {
  if (!ctx || !ctx->detector || !params || !params->image_data || max_detections <= 0 ||
      !detections) {
    return 0;
  }

  apriltag_detector_t* td = ctx->detector;
  td->nthreads = (int)params->nthreads;
  td->quad_decimate = params->quad_decimate;
  td->quad_sigma = params->quad_sigma;
  td->refine_edges = params->refine_edges != 0;
  td->decode_sharpening = params->decode_sharpening;
  td->debug = params->debug != 0;

  image_u8_t image = {
      .width = params->image_width,
      .height = params->image_height,
      .stride = params->image_stride,
      .buf = params->image_data,
  };

  zarray_t* found = apriltag_detector_detect(td, &image);
  if (!found) {
    return 0;
  }

  int count = zarray_size(found);
  if (count > max_detections) {
    count = max_detections;
  }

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

    apriltag_detection_info_t info = {
        .det = det,
        .tagsize = params->tag_size,
        .fx = params->camera_fx,
        .fy = params->camera_fy,
        .cx = params->camera_cx,
        .cy = params->camera_cy,
    };
    apriltag_pose_t pose = {0};
    out->error = estimate_tag_pose(&info, &pose);

    if (pose.R) {
      copy_row(&out->rotation.a, pose.R, 0);
      copy_row(&out->rotation.b, pose.R, 1);
      copy_row(&out->rotation.c, pose.R, 2);
      matd_destroy(pose.R);
    }
    if (pose.t) {
      out->translation.x = MATD_EL(pose.t, 0, 0);
      out->translation.y = MATD_EL(pose.t, 1, 0);
      out->translation.z = MATD_EL(pose.t, 2, 0);
      matd_destroy(pose.t);
    }
  }

  apriltag_detections_destroy(found);
  return count;
}
