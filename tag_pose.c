// Tag pose estimation that finds BOTH solutions of the planar square pose
// problem reliably.
//
// apriltag's estimate_tag_pose starts orthogonal iteration (OI) from the
// homography decomposition and looks for the second minimum with
// fix_pose_ambiguities. For nearly face-on tags that search often finds no
// second minimum (alt error = inf) while OI has settled in the wrong one: in a
// rendered field test, face-on tags 2.5-7 m away came out tilted by the viewing
// angle (~8 deg) and 0.8% too close, with no ambiguity reported.
//
// Here the two candidate rotations come from IPPE (Collins & Bartoli,
// "Infinitesimal Plane-Based Pose Estimation", IJCV 2014), which gives both
// solutions in closed form; each is polished with apriltag's OI. Those join
// apriltag's own solutions, the lowest error wins, and the best candidate that
// is a genuinely different pose is reported as the alternate.

#include "tag_pose.h"

#include <math.h>
#include <string.h>

#include <common/matd.h>

// Not declared in apriltag_pose.h but exported from apriltag_pose.c.
double orthogonal_iteration(matd_t** v, matd_t** p, matd_t** t, matd_t** R, int n_points, int n_steps);

#define OI_STEPS 50
#define MAX_CANDIDATES 4
// Two candidates closer than this (rotation angle) are the same minimum.
#define SAME_POSE_RAD (1.0 * 3.14159265358979323846 / 180.0)

typedef struct {
  matd_t* R;
  matd_t* t;
  double err;
} candidate_t;

// Solves the 8x8 system A x = b in place (Gaussian elimination, partial pivoting).
static int solve8(double A[8][8], double b[8], double x[8]) {
  for (int c = 0; c < 8; c++) {
    int piv = c;
    for (int r = c + 1; r < 8; r++)
      if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
    if (fabs(A[piv][c]) < 1e-15) return 0;
    if (piv != c) {
      for (int k = 0; k < 8; k++) {
        double tmp = A[c][k];
        A[c][k] = A[piv][k];
        A[piv][k] = tmp;
      }
      double tmp = b[c];
      b[c] = b[piv];
      b[piv] = tmp;
    }
    for (int r = c + 1; r < 8; r++) {
      double f = A[r][c] / A[c][c];
      for (int k = c; k < 8; k++) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  for (int r = 7; r >= 0; r--) {
    double s = b[r];
    for (int k = r + 1; k < 8; k++) s -= A[r][k] * x[k];
    x[r] = s / A[r][r];
  }
  return 1;
}

// Homography (h33 = 1) mapping model plane points to normalised image points.
static int homography4(const double model[4][2], const double img[4][2], double H[3][3]) {
  double A[8][8], b[8], h[8];
  for (int i = 0; i < 4; i++) {
    const double X = model[i][0], Y = model[i][1], u = img[i][0], v = img[i][1];
    double r0[8] = {X, Y, 1, 0, 0, 0, -u * X, -u * Y};
    double r1[8] = {0, 0, 0, X, Y, 1, -v * X, -v * Y};
    memcpy(A[2 * i], r0, sizeof(r0));
    memcpy(A[2 * i + 1], r1, sizeof(r1));
    b[2 * i] = u;
    b[2 * i + 1] = v;
  }
  if (!solve8(A, b, h)) return 0;
  H[0][0] = h[0]; H[0][1] = h[1]; H[0][2] = h[2];
  H[1][0] = h[3]; H[1][1] = h[4]; H[1][2] = h[5];
  H[2][0] = h[6]; H[2][1] = h[7]; H[2][2] = 1;
  return 1;
}

static void mat3_mul(const double A[3][3], const double B[3][3], double C[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
}

// IPPE: the two rotations consistent with the homography's Jacobian J at the
// model origin, which projects to normalised image point (p, q).
static int ippe_rotations(double j00, double j01, double j10, double j11, double p, double q,
                          double R1[3][3], double R2[3][3]) {
  // Rv rotates the z axis onto the viewing ray (p, q, 1).
  double Rv[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  const double t = sqrt(p * p + q * q);
  if (t > 1e-12) {
    const double s = sqrt(p * p + q * q + 1);
    const double cosv = 1 / s, sinv = sqrt(1 - 1 / (s * s));
    const double K[3][3] = {{0, 0, p / t}, {0, 0, q / t}, {-p / t, -q / t, 0}};
    double K2[3][3];
    mat3_mul(K, K, K2);
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) Rv[i][j] += sinv * K[i][j] + (1 - cosv) * K2[i][j];
  }

  const double b00 = Rv[0][0] - p * Rv[2][0], b01 = Rv[0][1] - p * Rv[2][1];
  const double b10 = Rv[1][0] - q * Rv[2][0], b11 = Rv[1][1] - q * Rv[2][1];
  const double det = b00 * b11 - b01 * b10;
  if (fabs(det) < 1e-15) return 0;
  const double i00 = b11 / det, i01 = -b01 / det, i10 = -b10 / det, i11 = b00 / det;

  const double a00 = i00 * j00 + i01 * j10, a01 = i00 * j01 + i01 * j11;
  const double a10 = i10 * j00 + i11 * j10, a11 = i10 * j01 + i11 * j11;

  const double ata00 = a00 * a00 + a10 * a10;
  const double ata01 = a00 * a01 + a10 * a11;
  const double ata11 = a01 * a01 + a11 * a11;
  const double gamma =
      sqrt(0.5 * (ata00 + ata11 + sqrt((ata00 - ata11) * (ata00 - ata11) + 4 * ata01 * ata01)));
  if (gamma < 1e-12) return 0;

  const double r00 = a00 / gamma, r01 = a01 / gamma, r10 = a10 / gamma, r11 = a11 / gamma;
  const double h0 = 1 - r00 * r00 - r10 * r10, h1 = 1 - r01 * r01 - r11 * r11;
  double c0 = sqrt(h0 > 0 ? h0 : 0), c1 = sqrt(h1 > 0 ? h1 : 0);
  if (-r00 * r01 - r10 * r11 < 0) c1 = -c1;

  // Columns 1 and 2 are the model x and y axes; column 3 is their cross product.
  const double A1[3][3] = {{r00, r01, r10 * c1 - c0 * r11},
                           {r10, r11, c0 * r01 - r00 * c1},
                           {c0, c1, r00 * r11 - r01 * r10}};
  const double A2[3][3] = {{r00, r01, c0 * r11 - r10 * c1},
                           {r10, r11, r00 * c1 - c0 * r01},
                           {-c0, -c1, r00 * r11 - r01 * r10}};
  mat3_mul(Rv, A1, R1);
  mat3_mul(Rv, A2, R2);
  return 1;
}

static double rotation_angle_between(const matd_t* A, const matd_t* B) {
  double tr = 0;
  for (int i = 0; i < 3; i++)
    for (int k = 0; k < 3; k++) tr += MATD_EL(A, k, i) * MATD_EL(B, k, i);
  double c = (tr - 1) / 2;
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  return acos(c);
}

static void add_candidate(candidate_t* list, int* n, matd_t* R, matd_t* t, double err) {
  // Behind the camera or degenerate: discard.
  if (!R || !t || !(err < HUGE_VAL) || MATD_EL(t, 2, 0) <= 0 || *n >= MAX_CANDIDATES) {
    matd_destroy(R);
    matd_destroy(t);
    return;
  }
  list[*n].R = R;
  list[*n].t = t;
  list[*n].err = err;
  (*n)++;
}

int tag_pose_estimate(apriltag_detection_info_t* info, tag_pose_result_t* out) {
  const double s = info->tagsize / 2.0;
  // Same object points and corner order as apriltag's pose code.
  const double model[4][2] = {{-s, s}, {s, s}, {s, -s}, {-s, -s}};
  double img[4][2];
  matd_t* p[4];
  matd_t* v[4];
  for (int i = 0; i < 4; i++) {
    img[i][0] = (info->det->p[i][0] - info->cx) / info->fx;
    img[i][1] = (info->det->p[i][1] - info->cy) / info->fy;
    p[i] = matd_create_data(3, 1, (double[]){model[i][0], model[i][1], 0});
    v[i] = matd_create_data(3, 1, (double[]){img[i][0], img[i][1], 1});
  }

  candidate_t cands[MAX_CANDIDATES];
  int n = 0;

  // apriltag's own pair.
  double err1 = HUGE_VAL, err2 = HUGE_VAL;
  apriltag_pose_t pose1 = {0}, pose2 = {0};
  estimate_tag_pose_orthogonal_iteration(info, &err1, &pose1, &err2, &pose2, OI_STEPS);
  add_candidate(cands, &n, pose1.R, pose1.t, err1);
  if (pose2.R) {
    add_candidate(cands, &n, pose2.R, pose2.t, err2);
  }

  // IPPE pair, each polished by OI.
  double H[3][3];
  if (homography4(model, img, H)) {
    const double u0 = H[0][2], v0 = H[1][2];  // h33 = 1
    const double j00 = H[0][0] - H[2][0] * u0, j01 = H[0][1] - H[2][1] * u0;
    const double j10 = H[1][0] - H[2][0] * v0, j11 = H[1][1] - H[2][1] * v0;
    double R1[3][3], R2[3][3];
    if (ippe_rotations(j00, j01, j10, j11, u0, v0, R1, R2)) {
      double (*Rs[2])[3] = {R1, R2};
      for (int k = 0; k < 2; k++) {
        matd_t* R = matd_create(3, 3);
        for (int i = 0; i < 3; i++)
          for (int j = 0; j < 3; j++) MATD_EL(R, i, j) = Rs[k][i][j];
        matd_t* t = NULL;
        double err = orthogonal_iteration(v, p, &t, &R, 4, OI_STEPS);
        add_candidate(cands, &n, R, t, err);
      }
    }
  }

  for (int i = 0; i < 4; i++) {
    matd_destroy(p[i]);
    matd_destroy(v[i]);
  }

  int best = -1, alt = -1;
  for (int i = 0; i < n; i++)
    if (best < 0 || cands[i].err < cands[best].err) best = i;
  if (best >= 0) {
    for (int i = 0; i < n; i++) {
      if (i == best || rotation_angle_between(cands[i].R, cands[best].R) < SAME_POSE_RAD) continue;
      if (alt < 0 || cands[i].err < cands[alt].err) alt = i;
    }
  }

  out->error = best >= 0 ? cands[best].err : HUGE_VAL;
  out->alt_error = alt >= 0 ? cands[alt].err : HUGE_VAL;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      out->R[i][j] = best >= 0 ? MATD_EL(cands[best].R, i, j) : (i == j);
      out->alt_R[i][j] = alt >= 0 ? MATD_EL(cands[alt].R, i, j) : 0;
    }
    out->t[i] = best >= 0 ? MATD_EL(cands[best].t, i, 0) : 0;
    out->alt_t[i] = alt >= 0 ? MATD_EL(cands[alt].t, i, 0) : 0;
  }

  for (int i = 0; i < n; i++) {
    matd_destroy(cands[i].R);
    matd_destroy(cands[i].t);
  }
  return best >= 0;
}
