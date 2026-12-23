// UnityAprilTags.h : C API consumed by the Unity package (see Unity/Runtime/Interop).
//
// This API was recovered from the Windows build of the original plugin
// (UnityAprilTags.dll, built 2025-02-22) after its source was lost. Struct
// layouts must stay in sync with Unity/Runtime/Interop/Types.cs.

#pragma once

#include <stdint.h>

#if defined(_WIN32) || defined(WIN32)
#define UNITY_APRILTAGS_API __declspec(dllexport)
#elif defined(__GNUC__) || defined(__clang__)
#define UNITY_APRILTAGS_API __attribute__((visibility("default")))
#else
#define UNITY_APRILTAGS_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

// Tag family indices accepted by UnityAprilTags_Create.
typedef enum UnityAprilTags_Family {
  UNITY_APRILTAGS_TAG16H5 = 0,
  UNITY_APRILTAGS_TAG25H9 = 1,
  UNITY_APRILTAGS_TAG36H10 = 2,
  UNITY_APRILTAGS_TAG36H11 = 3,
  UNITY_APRILTAGS_TAGCIRCLE21H7 = 4,
  UNITY_APRILTAGS_TAGCIRCLE49H12 = 5,
  UNITY_APRILTAGS_TAGCUSTOM48H12 = 6,
  UNITY_APRILTAGS_TAGSTANDARD41H12 = 7,
  UNITY_APRILTAGS_TAGSTANDARD52H13 = 8,
  UNITY_APRILTAGS_FAMILY_COUNT
} UnityAprilTags_Family;

// Per-call detector settings, image, and pose parameters.
// Matches Interop.DetectionParams (sequential layout, 0x68 bytes on 64-bit).
//
// Pixel coordinates (corners, center, camera_cx/cy) put (0,0) at the top-left
// CORNER of the first pixel, so the centre of an image is (width/2, height/2).
// Set tag_size <= 0 to skip pose estimation.
typedef struct UnityAprilTags_DetectionParams {
  uint32_t nthreads;          // 0x00
  uint32_t refine_edges;      // 0x04  nonzero = true
  float quad_decimate;        // 0x08
  float quad_sigma;           // 0x0C
  double decode_sharpening;   // 0x10

  int32_t image_width;        // 0x18
  int32_t image_height;       // 0x1C
  int32_t image_stride;       // 0x20
  uint8_t* image_data;        // 0x28  8-bit grayscale, row 0 = top

  double tag_size;            // 0x30  meters, edge of the black square

  double camera_fx;           // 0x38
  double camera_fy;           // 0x40
  double camera_cx;           // 0x48
  double camera_cy;           // 0x50

  uint32_t debug;             // 0x58  nonzero = true
  uint32_t flip_y;            // 0x5C  nonzero = image_data row 0 is the BOTTOM row (Unity
                              //       texture/readback order). The plugin flips into an
                              //       internal buffer so results are always top-left based.
  uint32_t linearize;         // 0x60  nonzero = image_data is gamma (sRGB-like) encoded, as camera
                              //       images and Unity renders are; locate tag edges in linear
                              //       light. Edges blurred in linear light (optics,
                              //       anti-aliasing) and then gamma encoded look shifted toward
                              //       the dark side, which makes tags look ~0.3-0.5 px small and
                              //       biases distance by several % at range. Quads are still
                              //       found and decoded on the original image (more contrast in
                              //       the darks); only corner refinement uses the linear copy.
                              //       Needs refine_edges. Costs one LUT pass.
  uint32_t reserved;          // 0x64
} UnityAprilTags_DetectionParams;

typedef struct UnityAprilTags_Vec2d {
  double x, y;
} UnityAprilTags_Vec2d;

typedef struct UnityAprilTags_Vec3d {
  double x, y, z;
} UnityAprilTags_Vec3d;

// Row-major 3x3 matrix: a, b, c are rows 0, 1, 2.
typedef struct UnityAprilTags_Mat3x3d {
  UnityAprilTags_Vec3d a, b, c;
} UnityAprilTags_Mat3x3d;

// One detection with its estimated pose in the camera frame
// (apriltag convention: camera x right, y down, z forward; tag frame x right,
// y down as printed, z into the tag face, origin at the tag centre).
// Corners run counter-clockwise as seen in the image starting bottom-left:
// bottom-left, bottom-right, top-right, top-left of the tag as printed.
//
// Pose estimation for a planar square has two local minima. rotation /
// translation / error is the better one; alt_* is the other (alt_error is
// +inf when there was no second solution). A ratio error / alt_error close to
// 1 means the pose is ambiguous (typical for small or nearly frontal tags).
// Matches Interop.Detection (sequential layout, 0x130 bytes).
typedef struct UnityAprilTags_Detection {
  int32_t id;                         // 0x00
  int32_t hamming_distance;           // 0x04
  float decision_margin;              // 0x08
  UnityAprilTags_Vec2d image_pos;     // 0x10  tag center, pixels
  UnityAprilTags_Vec2d corner_0;      // 0x20
  UnityAprilTags_Vec2d corner_1;      // 0x30
  UnityAprilTags_Vec2d corner_2;      // 0x40
  UnityAprilTags_Vec2d corner_3;      // 0x50

  UnityAprilTags_Mat3x3d rotation;    // 0x60
  UnityAprilTags_Vec3d translation;   // 0xA8
  double error;                       // 0xC0  object-space error, m^2 (sum over corners)

  UnityAprilTags_Mat3x3d alt_rotation;  // 0xC8
  UnityAprilTags_Vec3d alt_translation; // 0x110
  double alt_error;                     // 0x128
} UnityAprilTags_Detection;

typedef struct UnityAprilTags_Context UnityAprilTags_Context;

// Creates a detector for one tag family. Returns NULL on failure or an
// unknown family index.
UNITY_APRILTAGS_API UnityAprilTags_Context* UnityAprilTags_Create(int32_t family_idx);

// Destroys a context. NULL is allowed.
UNITY_APRILTAGS_API void UnityAprilTags_Destroy(UnityAprilTags_Context* ctx);

// Version of this API. Bumped whenever a struct layout or function changes, so
// the C# side can refuse to run against a stale binary.
#define UNITY_APRILTAGS_API_VERSION 4
UNITY_APRILTAGS_API int32_t UnityAprilTags_GetApiVersion(void);

// Applies params to the detector, detects tags in the image, estimates each
// tag's pose and writes up to max_detections results. Returns the number of
// results written (0 on error). Detections are sorted by id. A context must
// not be used from two threads at once; separate contexts are independent.
UNITY_APRILTAGS_API int32_t UnityAprilTags_DetectWithPose(
    UnityAprilTags_Context* ctx, const UnityAprilTags_DetectionParams* params,
    UnityAprilTags_Detection* detections, int32_t max_detections);

#ifdef __cplusplus
}
#endif
