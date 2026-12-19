# UnityAprilTags

AprilTag detection and pose estimation for Unity. A small C library wraps
[AprilRobotics apriltag v3.4.2](https://github.com/AprilRobotics/apriltag) (all
nine tag families) behind a three-function API, and a Unity package calls it
through P/Invoke.

## Layout

| Path | What it is |
| --- | --- |
| `UnityAprilTags.h`, `UnityAprilTags.c` | Native plugin API and implementation |
| `tests/` | Desktop smoke test: renders a tag, detects it, checks id and pose |
| `Unity/` | Unity package (`com.yann.unityapriltags`): C# bindings and `ApriltagDetector` |
| `Unity/Samples~/SceneCameraDetector` | Sample MonoBehaviour that detects tags in a scene camera render |

## Native API

```c
UnityAprilTags_Context* UnityAprilTags_Create(int32_t family_idx);
void UnityAprilTags_Destroy(UnityAprilTags_Context* ctx);
int32_t UnityAprilTags_DetectWithPose(UnityAprilTags_Context* ctx,
                                      const UnityAprilTags_DetectionParams* params,
                                      UnityAprilTags_Detection* detections,
                                      int32_t max_detections);
```

`DetectWithPose` takes an 8-bit grayscale image (row 0 at the top), camera
intrinsics in pixels and the tag size in meters, and fills one
`UnityAprilTags_Detection` per tag: id, decode quality, center and corners in
pixels, and the pose from `estimate_tag_pose` (rotation rows, translation in
meters, apriltag camera frame: x right, y down, z forward).

The struct layouts must stay in sync with `Unity/Runtime/Interop/Types.cs`. The
smoke test asserts the offsets at compile time.

## Building

```sh
cmake --preset linux-release        # or windows-x64-release, macos-release, iphoneos-release
cmake --build --preset linux-release
ctest --test-dir out/build/linux-release --output-on-failure
```

CI builds all four platforms and uploads the libraries as artifacts.

## Using it in Unity

Add the package from git:

```
https://github.com/ithompson/UnityAprilTags.git?path=Unity
```

Prebuilt native libraries are not checked in. Copy the CI artifacts into your
project (or into the package) and set their import settings:

| File | Platform settings |
| --- | --- |
| `Plugins/Windows/UnityAprilTags.dll` | Editor + Standalone Windows x64 |
| `Plugins/macOS/libUnityAprilTags.dylib` | Editor + Standalone macOS (universal) |
| `Plugins/Linux/libUnityAprilTags.so` | Editor + Standalone Linux x64 |
| `Plugins/iOS/libUnityAprilTags.a` | iOS only (linked statically; the C# side uses `__Internal`) |

```csharp
var detector = new ApriltagDetector(Family.Tag36h11, maxDetections: 64) { tag_size = 0.1651 };
TagDetection[] tags = detector.Detect(r8Texture, new CameraIntrinsics { fx = fx, fy = fy, cx = cx, cy = cy });
```

`Detect` expects a readable `TextureFormat.R8` texture and flips it vertically
in place before detection.

## History

The original source for the working plugin was lost. This version was rebuilt
from what survived in an older Unity project: the C# scripts (unchanged apart
from one fix, below) and the Windows `UnityAprilTags.dll` from February 2025.
The native API, struct layouts and behavior were recovered from that DLL's
exports and disassembly. The macOS, iOS and Linux binaries that survived were
still the earlier placeholder builds (`do_stuff`/`do_apriltags`) and had no
detection code.

Differences from the original:

- The C# `_Destroy` binding pointed at `UnityAprilTags_Create`, so disposing a
  detector created a new context instead of freeing it. It now calls
  `UnityAprilTags_Destroy`.
- The original native code never freed the pose matrices from
  `estimate_tag_pose`, leaking two small allocations per detection per frame.
- Added null and range checks on all arguments.
- The Linux shared library now links pthreads and libm, so it has no unresolved
  symbols.
