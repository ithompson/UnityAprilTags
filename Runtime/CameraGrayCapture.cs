using System;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;

namespace Yann.UnityApriltags
{
    /// <summary>
    /// Renders a Unity camera into an offscreen image, converts it to grayscale on the GPU and reads it back
    /// asynchronously into a <see cref="TagDetectionWorker"/>. Use it to run the detector against a rendered
    /// scene (a stand-in for a real camera), with the camera's pose and intrinsics as ground truth.
    /// </summary>
    public sealed class CameraGrayCapture : IDisposable
    {
        private readonly RenderTexture colorTarget;
        private readonly RenderTexture grayTarget;
        private readonly Material grayscaleMaterial;
        private bool pending;

        public int width => grayTarget.width;
        public int height => grayTarget.height;

        /// <summary>The grayscale image the detector sees (for debug display).</summary>
        public RenderTexture grayTexture => grayTarget;

        /// <summary>
        /// Row order of AsyncGPUReadback data: Unity returns render textures bottom row first. Exposed in case
        /// a platform differs; if tags stop decoding entirely on a new graphics API, try flipping this.
        /// </summary>
        public bool readbackBottomUp = true;

        /// <summary>True while a readback is in flight.</summary>
        public bool isPending => pending;

        /// <param name="supersample">
        /// 1 or 2. At 2 the camera renders at twice the size and each output pixel is the average of 2x2 rendered
        /// pixels (in linear light, like a lens), on top of MSAA. Without it, edges that line up with the pixel
        /// grid are hard steps and their position snaps to pixel boundaries, which shows up as a repeatable
        /// pose error (identical for every tag seen from the same relative viewpoint) that a real camera
        /// would not have.
        /// </param>
        public CameraGrayCapture(int width, int height, int antiAliasing = 4, int supersample = 2)
        {
            if (supersample != 1 && supersample != 2)
                throw new ArgumentOutOfRangeException(nameof(supersample), supersample, "must be 1 or 2");
            var shader = Resources.Load<Shader>("UnityAprilTagsGrayscale");
            if (shader == null)
                throw new InvalidOperationException("UnityAprilTagsGrayscale shader is missing from Resources");
            grayscaleMaterial = new Material(shader) { hideFlags = HideFlags.HideAndDontSave };

            colorTarget = new RenderTexture(width * supersample, height * supersample, 24, RenderTextureFormat.ARGB32,
                RenderTextureReadWrite.sRGB)
            {
                name = "AprilTag Capture Color",
                antiAliasing = Mathf.Max(1, antiAliasing),
                // Bilinear at the output pixel centres = exact 2x2 box average, filtered in linear space.
                filterMode = FilterMode.Bilinear,
                hideFlags = HideFlags.HideAndDontSave,
            };
            grayTarget = new RenderTexture(width, height, 0, GraphicsFormat.R8_UNorm)
            {
                name = "AprilTag Capture Gray",
                hideFlags = HideFlags.HideAndDontSave,
            };
            colorTarget.Create();
            grayTarget.Create();
        }

        /// <summary>
        /// Renders <paramref name="camera"/> at the capture resolution (its FOV, clip planes and pose are used
        /// as they are; its own target is restored afterwards) and starts the readback. When the pixels arrive
        /// they are submitted to <paramref name="worker"/> with the camera pose and intrinsics from render time.
        /// Returns false without rendering if a readback or the worker is still busy.
        /// </summary>
        public bool TryCapture(Camera camera, TagDetectionWorker worker, double timestamp = 0)
        {
            if (pending || worker.isBusy)
                return false;

            Render(camera, out var intrinsics, out var cameraPose);

            pending = true;
            int w = width, h = height;
            bool bottomUp = readbackBottomUp;
            AsyncGPUReadback.Request(grayTarget, 0, TextureFormat.R8, request =>
            {
                pending = false;
                if (request.hasError || worker == null)
                    return;
                var data = request.GetData<byte>();
                worker.TrySubmit(data, w, h, w, bottomUp, intrinsics, cameraPose, timestamp);
            });
            return true;
        }

        /// <summary>
        /// Synchronous version of <see cref="TryCapture"/> for editor tools and tests: renders, waits for the
        /// GPU, runs detection on the calling thread and returns the frame.
        /// </summary>
        public TagDetectionFrame CaptureAndDetect(Camera camera, ApriltagDetector detector, double timestamp = 0)
        {
            if (pending)
                AsyncGPUReadback.WaitAllRequests();
            Render(camera, out var intrinsics, out var cameraPose);
            var request = AsyncGPUReadback.Request(grayTarget, 0, TextureFormat.R8);
            request.WaitForCompletion();
            if (request.hasError)
                throw new InvalidOperationException("GPU readback of the capture failed");

            var frame = new TagDetectionFrame
            {
                cameraPose = cameraPose,
                intrinsics = intrinsics,
                width = width,
                height = height,
                timestamp = timestamp,
            };
            var stopwatch = System.Diagnostics.Stopwatch.StartNew();
            var image = GrayImage.FromNativeArray(request.GetData<byte>(), width, height, width, readbackBottomUp);
            detector.Detect(image, intrinsics, frame.detections);
            frame.detectMilliseconds = stopwatch.Elapsed.TotalMilliseconds;
            return frame;
        }

        private void Render(Camera camera, out CameraIntrinsics intrinsics, out Pose cameraPose)
        {
            var previousTarget = camera.targetTexture;
            camera.targetTexture = colorTarget;
            try
            {
                camera.aspect = (float)width / height;
                // Same field of view at either render size, so intrinsics are for the output image.
                intrinsics = CameraIntrinsics.FromCamera(camera, width, height);
                camera.Render();
            }
            finally
            {
                camera.targetTexture = previousTarget;
                camera.ResetAspect();
            }
            cameraPose = new Pose(camera.transform.position, camera.transform.rotation);
            Graphics.Blit(colorTarget, grayTarget, grayscaleMaterial);
        }

        /// <summary>Blocks until the readback in flight (if any) has been handed to the worker.</summary>
        public void WaitForReadback()
        {
            AsyncGPUReadback.WaitAllRequests();
        }

        public void Dispose()
        {
            if (pending)
                AsyncGPUReadback.WaitAllRequests();
            DestroyObject(colorTarget);
            DestroyObject(grayTarget);
            DestroyObject(grayscaleMaterial);
        }

        private static void DestroyObject(UnityEngine.Object obj)
        {
            if (obj == null)
                return;
            if (Application.isPlaying)
                UnityEngine.Object.Destroy(obj);
            else
                UnityEngine.Object.DestroyImmediate(obj);
        }
    }
}
