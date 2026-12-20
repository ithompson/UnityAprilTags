using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using UnityEngine;

namespace Yann.UnityApriltags
{
    /// <summary>The detections for one submitted frame plus what was known about the camera when it was captured.</summary>
    public sealed class TagDetectionFrame
    {
        public readonly List<TagDetection> detections = new List<TagDetection>();
        /// <summary>World pose of the camera (Unity camera space axes) when the image was captured.</summary>
        public Pose cameraPose;
        public CameraIntrinsics intrinsics;
        public int width, height;
        /// <summary>Caller-supplied timestamp or frame number, passed through untouched.</summary>
        public double timestamp;
        /// <summary>Time spent in the native detector.</summary>
        public double detectMilliseconds;

        /// <summary>World pose of a detection's tag (Unity Quad axes: +Z into the tag).</summary>
        public Pose GetWorldPose(in TagDetection detection) => detection.pose.GetTransformedBy(cameraPose);
    }

    /// <summary>
    /// Runs an <see cref="ApriltagDetector"/> off the main thread. Submit frames from the main thread (the
    /// pixels are copied, so the source buffer can be released straight away); a frame submitted while the
    /// previous one is still being processed is dropped. Poll <see cref="TryGetResult"/> each frame.
    /// </summary>
    public sealed class TagDetectionWorker : IDisposable
    {
        private readonly ApriltagDetector detector;
        private readonly bool ownsDetector;
        private byte[] pixels = Array.Empty<byte>();
        private TagDetectionFrame working = new TagDetectionFrame();
        private TagDetectionFrame completed;
        private int busy;
        private volatile bool disposed;
        private Exception error;

        public TagDetectionWorker(ApriltagDetector detector, bool ownsDetector = true)
        {
            this.detector = detector ?? throw new ArgumentNullException(nameof(detector));
            this.ownsDetector = ownsDetector;
        }

        public ApriltagDetector Detector => detector;

        /// <summary>True while a frame is being processed.</summary>
        public bool isBusy => Volatile.Read(ref busy) != 0;

        /// <summary>Frames dropped because the worker was still busy.</summary>
        public int droppedFrames { get; private set; }

        /// <summary>
        /// Copies an 8-bit grayscale image and starts detecting tags in it. Returns false (and drops the frame)
        /// if the previous frame is still being processed.
        /// </summary>
        public unsafe bool TrySubmit(IntPtr data, int width, int height, int stride, bool bottomUp,
            in CameraIntrinsics intrinsics, Pose cameraPose, double timestamp = 0)
        {
            if (disposed)
                throw new ObjectDisposedException(nameof(TagDetectionWorker));
            if (Interlocked.CompareExchange(ref busy, 1, 0) != 0)
            {
                droppedFrames++;
                return false;
            }

            // Pack rows tightly; the copy is what lets the caller release the source immediately.
            int size = width * height;
            if (pixels.Length < size)
                pixels = new byte[size];
            fixed (byte* dst = pixels)
            {
                byte* src = (byte*)data;
                if (stride == width)
                    UnsafeUtility.MemCpy(dst, src, size);
                else
                    for (int y = 0; y < height; y++)
                        UnsafeUtility.MemCpy(dst + y * width, src + (long)y * stride, width);
            }

            var frame = working;
            frame.cameraPose = cameraPose;
            frame.intrinsics = intrinsics;
            frame.width = width;
            frame.height = height;
            frame.timestamp = timestamp;
            var localPixels = pixels;
            var localIntrinsics = intrinsics;

            Task.Run(() =>
            {
                try
                {
                    var stopwatch = Stopwatch.StartNew();
                    fixed (byte* p = localPixels)
                    {
                        var image = new GrayImage((IntPtr)p, width, height, width, bottomUp);
                        detector.Detect(image, localIntrinsics, frame.detections);
                    }
                    frame.detectMilliseconds = stopwatch.Elapsed.TotalMilliseconds;
                    lock (this)
                    {
                        // Hand the finished frame over and recycle the previous result object.
                        working = completed ?? new TagDetectionFrame();
                        completed = frame;
                    }
                }
                catch (Exception e)
                {
                    lock (this)
                        error = e;
                }
                finally
                {
                    Volatile.Write(ref busy, 0);
                }
            });
            return true;
        }

        public bool TrySubmit(NativeArray<byte> data, int width, int height, int stride, bool bottomUp,
            in CameraIntrinsics intrinsics, Pose cameraPose, double timestamp = 0)
        {
            if ((long)stride * (height - 1) + width > data.Length)
                throw new ArgumentException("pixel buffer is smaller than width/height/stride describe");
            unsafe
            {
                return TrySubmit((IntPtr)NativeArrayUnsafeUtility.GetUnsafeReadOnlyPtr(data), width, height, stride,
                    bottomUp, intrinsics, cameraPose, timestamp);
            }
        }

        /// <summary>
        /// Takes the newest finished frame, if there is one since the last call. A frame handed out here is
        /// never written to again, so it can be kept. Rethrows detector exceptions on the calling thread.
        /// </summary>
        public bool TryGetResult(out TagDetectionFrame frame)
        {
            lock (this)
            {
                if (error != null)
                {
                    var e = error;
                    error = null;
                    throw new InvalidOperationException("AprilTag detection failed", e);
                }
                frame = completed;
                if (frame == null)
                    return false;
                completed = null;
                return true;
            }
        }

        /// <summary>Blocks until the current frame (if any) is done. For tests and editor tools.</summary>
        public void WaitForIdle(int timeoutMs = 10000)
        {
            var stopwatch = Stopwatch.StartNew();
            while (isBusy && stopwatch.ElapsedMilliseconds < timeoutMs)
                Thread.Sleep(1);
        }

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            WaitForIdle();
            if (ownsDetector)
                detector.Dispose();
        }
    }
}
