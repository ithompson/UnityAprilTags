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

        public CameraGrayCapture(int width, int height, int antiAliasing = 4)
        {
            var shader = Resources.Load<Shader>("UnityAprilTagsGrayscale");
            if (shader == null)
                throw new InvalidOperationException("UnityAprilTagsGrayscale shader is missing from Resources");
            grayscaleMaterial = new Material(shader) { hideFlags = HideFlags.HideAndDontSave };

            colorTarget = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB)
            {
                name = "AprilTag Capture Color",
                antiAliasing = Mathf.Max(1, antiAliasing),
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

            var previousTarget = camera.targetTexture;
            CameraIntrinsics intrinsics;
            camera.targetTexture = colorTarget;
            try
            {
                camera.aspect = (float)width / height;
                intrinsics = CameraIntrinsics.FromCamera(camera, width, height);
                camera.Render();
            }
            finally
            {
                camera.targetTexture = previousTarget;
                camera.ResetAspect();
            }
            var cameraPose = new Pose(camera.transform.position, camera.transform.rotation);

            Graphics.Blit(colorTarget, grayTarget, grayscaleMaterial);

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
