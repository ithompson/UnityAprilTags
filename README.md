# UnityAprilTags

AprilTag detection and pose estimation for Unity. A small C library wraps
[AprilRobotics apriltag](https://github.com/AprilRobotics/apriltag) (pinned to
a December 2026 master commit; all nine tag families) behind a small API, and a
Unity package calls it through P/Invoke. Targets Windows, macOS, Linux and iOS
(iPad).

## Layout

| Path | What it is |
| --- | --- |
| `UnityAprilTags.h`, `UnityAprilTags.c` | Native plugin API and implementation |
| `tests/smoke_test.c` | Struct layout checks and a frontal-tag detection |
| `tests/pose_test.c` | Perspective renders of five tags at 1.5-6 m: corner, pose and convention checks; `--bench N` times decimation and thread settings |
| `Unity/` | Unity package (`com.yann.unityapriltags`): C# bindings and `ApriltagDetector` |
| `Unity/Samples~/SceneCameraDetector` | Sample MonoBehaviour that detects tags in a scene camera render |

## Native API

```c
int32_t UnityAprilTags_GetApiVersion(void);   // 2
UnityAprilTags_Context* UnityAprilTags_Create(int32_t family_idx);
void UnityAprilTags_Destroy(UnityAprilTags_Context* ctx);
int32_t UnityAprilTags_DetectWithPose(UnityAprilTags_Context* ctx,
                                      const UnityAprilTags_DetectionParams* params,
                                      UnityAprilTags_Detection* detections,
                                      int32_t max_detections);
```

`DetectWithPose` takes an 8-bit grayscale image (top-down, or bottom-up with
`flip_y`), camera intrinsics in pixels and the tag size in meters, and fills one
`UnityAprilTags_Detection` per tag, sorted by id: id, decode quality, center
and corners in pixels, and both solutions of the planar pose problem (best and
alternate, with their errors) in apriltag's camera frame (x right, y down,
z forward). Pixel (0,0) is the top-left corner of the first pixel. `tag_size`
<= 0 skips pose estimation.

The struct layouts must stay in sync with `Unity/Runtime/Interop/Types.cs`. The
smoke test asserts the offsets at compile time, and the C# side refuses to run
against a library with a different `GetApiVersion`.

## Building

```sh
cmake --preset linux-release        # or windows-x64-release, macos-release, iphoneos-release
cmake --build --preset linux-release
ctest --test-dir out/build/linux-release --output-on-failure
out/build/linux-release/tests/UnityAprilTagsPoseTest --bench 20
```

CI builds and tests all four platforms on every pull request and assembles
`Unity/Plugins` as a workflow artifact.

## Releasing

Binaries are never committed to `main`; only their `.meta` files (Unity import
settings) are. To publish a version, bump `version` in `Unity/package.json`,
merge, then push a matching tag:

```sh
git tag v0.2.0 && git push origin v0.2.0
```

The Release workflow builds every platform, then publishes a GitHub Release
with `com.yann.unityapriltags-<version>.tgz` (the whole package, binaries
included) and a Plugins zip, and pushes a `upm/v0.2.0` tag whose tree is the
ready-to-use package. Tags with a suffix (`v0.2.0-pre.5`) are published as
pre-releases.

## Using it in Unity

Add a released version by git URL (the `upm/` tag includes the binaries):

```
https://github.com/ithompson/UnityAprilTags.git#upm/v0.2.0
```

or download the release `.tgz` and reference it with
`"com.yann.unityapriltags": "file:<path>/com.yann.unityapriltags-0.2.0.tgz"`.
For plugin development, build locally (or take the CI artifact), copy the
libraries into `Unity/Plugins` and reference the folder with `file:`.

Libraries: Windows x64, macOS universal, Linux x64 and an iOS arm64 static
library (the iOS C# binding uses `__Internal`).

```csharp
using var detector = new ApriltagDetector(Family.Tag36h11) { tagSize = 0.1651 };
var results = new List<TagDetection>();
detector.Detect(new GrayImage(ptr, width, height, stride, bottomUp: false), intrinsics, results);
```

- `TagDetection.pose` is in Unity camera space (x right, y up, z forward). The
  tag's axes match a Unity Quad: +X printed right, +Y printed top, +Z into the
  tag. `ambiguity` near 1 means the orientation is unreliable.
- `maxHammingDistance` (default 1) and `minDecisionMargin` (default 25) filter
  weak decodes.
- `TagDetectionWorker` runs detection on a thread-pool thread and drops frames
  while busy, so the main thread never waits on the detector.
- `CameraGrayCapture` renders a Unity camera offscreen, converts it to
  grayscale on the GPU and reads it back asynchronously into a worker, with the
  camera's pose and intrinsics (`CameraIntrinsics.FromCamera`) attached. Use it
  to test against rendered scenes.
- For AR Foundation, pass the luminance plane of `XRCpuImage` (plane 0) with
  the intrinsics from `ARCameraManager.TryGetIntrinsics`; no conversion or copy
  on the main thread beyond the worker's memcpy.

Performance on a 1920x1440 frame (pose test image, 4-core cloud x86 VM): about
90 ms single-threaded and 35 ms with 4 threads at `quadDecimate` 2; 20 ms with
decimate 3 at the cost of the smallest tags.

## History

The original source for the working plugin was lost. This version was rebuilt
from what survived in an older Unity project: the C# scripts (unchanged apart
from one fix, below) and the Windows `UnityAprilTags.dll` from February 2025.
The native API, struct layouts and behavior were recovered from that DLL's
exports and disassembly. The macOS, iOS and Linux binaries that survived were
still the earlier placeholder builds (`do_stuff`/`do_apriltags`) and had no
detection code.

Differences from the original (API v1):

- The C# `_Destroy` binding pointed at `UnityAprilTags_Create`, so disposing a
  detector created a new context instead of freeing it. It now calls
  `UnityAprilTags_Destroy`.
- The original native code never freed the pose matrices from
  `estimate_tag_pose`, leaking two small allocations per detection per frame.
- Added null and range checks on all arguments.
- The Linux shared library now links pthreads and libm, so it has no unresolved
  symbols.

API v3 adds `linearize`: Unity renders and camera images are gamma encoded
after blur, which shifts edges toward the dark side and made tags read ~0.45 px
small in a rendered-field test (75-100 mm too far at 4.5-7 m). Converting to
linear light first removes the bias; the pose test now renders that way.
Pose estimation (`tag_pose.c`) seeds apriltag's orthogonal iteration from both
IPPE solutions as well as apriltag's own, so the alternate solution is found
for face-on tags too. apriltag alone often settled in the wrong minimum for a
tag seen nearly face-on and reported no alternate (in the rendered-field test,
face-on tags read ~8 degrees tilted and 0.8% too close). Now either the
right pose wins or `ambiguity` says the image can't tell.

API v4 applies the linear copy only to corner refinement (a small patch to
apriltag in `patches/`), because decoding on it lost 9-20% of detections
beyond 1 m: linear light has little contrast in the darks.

API v2 (December 2026): apriltag moved from v3.4.2 to a master commit with the
v3.4.3 pixel-convention fix (corners were biased by up to half a pixel with
decimation or edge refinement), multithreading and robustness fixes. Added
bottom-up input, the alternate pose, results sorted by id, and the version
check. The C# side no longer flips the caller's texture in place (and needs no
Burst), converts the rotation exactly rather than by negating Euler angles,
does not allocate per call, and is safe to use from a worker thread.
