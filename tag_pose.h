// Two-solution tag pose estimation (IPPE + apriltag orthogonal iteration).
// See tag_pose.c.
#pragma once

#include <apriltag.h>
#include <apriltag_pose.h>

typedef struct {
  double R[3][3], t[3], error;              // best solution (tag -> camera)
  double alt_R[3][3], alt_t[3], alt_error;  // other minimum; alt_error = HUGE_VAL if none
} tag_pose_result_t;

// Returns 0 if no pose could be estimated.
int tag_pose_estimate(apriltag_detection_info_t* info, tag_pose_result_t* out);
