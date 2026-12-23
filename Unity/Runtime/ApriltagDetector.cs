using System;
using System.Collections.Generic;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using UnityEngine;
using Yann.UnityApriltags.Interop;

namespace Yann.UnityApriltags
{
    /// <summary>Tag families. Values match the native plugin's family indices.</summary>
    public enum Family
    {
        Tag16h5 = 0,
        Tag25h9 = 1,
        Tag36h10 = 2,
        Tag36h11 = 3,
        TagCircle21h7 = 4,
        TagCircle49h12 = 5,
        TagCustom48h12 = 6,
        TagStandard41h12 = 7,
        TagStandard52h13 = 8,
    }

    /// <summary>
    /// Pinhole intrinsics in pixels for the image passed to the detector. Pixel (0,0) is the top-left
    /// corner of the first pixel, so a centred principal point is (width / 2, height / 2).
    /// </summary>
    public struct CameraIntrinsics
    {
        public double fx, fy, cx, cy;

        /// <summary>
        /// Intrinsics of a Unity camera rendering into a <paramref name="width"/> x <paramref name="height"/>
        /// image, taken from its projection matrix (so FOV, physical camera settings and lens shift all count).
        /// </summary>
        public static CameraIntrinsics FromCamera(Camera camera, int width, int height)
        {
            return FromProjectionMatrix(camera.projectionMatrix, width, height);
        }

        /// <summary>Intrinsics from a Unity (OpenGL-style) perspective projection matrix.</summary>
        public static CameraIntrinsics FromProjectionMatrix(Matrix4x4 projection, int width, int height)
        {
            return new CameraIntrinsics
            {
                fx = projection.m00 * width * 0.5,
                fy = projection.m11 * height * 0.5,
                cx = width * 0.5 * (1.0 - projection.m02),
                cy = height * 0.5 * (1.0 + projection.m12),
            };
        }

        /// <summary>The same camera for an image scaled by <paramref name="scale"/> (e.g. 0.5 for half size).</summary>
        public CameraIntrinsics Scaled(double scale) =>
            new CameraIntrinsics { fx = fx * scale, fy = fy * scale, cx = cx * scale, cy = cy * scale };
    }

    /// <summary>An 8-bit grayscale image in memory the caller keeps alive for the duration of a detect call.</summary>
    public readonly struct GrayImage
    {
        public readonly IntPtr data;
        public readonly int width;
        public readonly int height;
        /// <summary>Bytes from one row to the next (at least <see cref="width"/>).</summary>
        public readonly int stride;
        /// <summary>True when the first row in memory is the bottom of the picture (Unity texture and readback order).</summary>
        public readonly bool bottomUp;

        public GrayImage(IntPtr data, int width, int height, int stride, bool bottomUp)
        {
            this.data = data;
            this.width = width;
            this.height = height;
            this.stride = stride;
            this.bottomUp = bottomUp;
        }

        public static unsafe GrayImage FromNativeArray(NativeArray<byte> pixels, int width, int height, int stride, bool bottomUp)
        {
            if ((long)stride * (height - 1) + width > pixels.Length)
                throw new ArgumentException("pixel buffer is smaller than width/height/stride describe");
            return new GrayImage((IntPtr)NativeArrayUnsafeUtility.GetUnsafeReadOnlyPtr(pixels), width, height, stride, bottomUp);
        }
    }

    /// <summary>
    /// One detected tag.
    /// <para>
    /// Image coordinates are pixels from the top-left corner of the image, y down. Corners are the black
    /// square's bottom-left, bottom-right, top-right and top-left as printed.
    /// </para>
    /// <para>
    /// <see cref="pose"/> is in Unity camera space (x right, y up, z forward; transform it with the camera's
    /// localToWorldMatrix / Transform to get world space). The tag's own axes follow Unity's Quad: +X to the
    /// printed right, +Y to the printed top, and +Z pointing INTO the tag, away from someone reading it.
    /// Rotate by 180 degrees about Y to get a frame whose +Z points out of the printed face.
    /// </para>
    /// </summary>
    public struct TagDetection
    {
        public int id;
        public int hammingDistance;
        public float decisionMargin;
        public Vector2 imageCenter;
        public Vector2 corner0, corner1, corner2, corner3;

        /// <summary>Best pose solution, Unity camera space. Only valid when <see cref="hasPose"/>.</summary>
        public Pose pose;
        /// <summary>The other local minimum of the planar pose problem.</summary>
        public Pose alternatePose;
        /// <summary>Object-space error of <see cref="pose"/> (m², summed over corners).</summary>
        public double poseError;
        /// <summary>Object-space error of <see cref="alternatePose"/>; +inf if there was none.</summary>
        public double alternatePoseError;
        public bool hasPose;

        /// <summary>
        /// poseError / alternatePoseError, 0..1. Near 1 the two solutions fit equally well and the
        /// orientation can flip between frames; small or face-on tags are the usual cause.
        /// </summary>
        public double ambiguity =>
            double.IsInfinity(alternatePoseError) || alternatePoseError <= 0 ? 0 : poseError / alternatePoseError;

        public Vector2 GetCorner(int index)
        {
            switch (index)
            {
                case 0: return corner0;
                case 1: return corner1;
                case 2: return corner2;
                case 3: return corner3;
                default: throw new ArgumentOutOfRangeException(nameof(index));
            }
        }

        // Legacy names used by the original sample.
        public Vector3 cameraSpacePosition => pose.position;
        public Quaternion cameraSpaceRotation => pose.rotation;
    }

    /// <summary>
    /// AprilTag detector backed by the native plugin. Safe to call from a worker thread; calls on one
    /// detector are serialised. Dispose it (or let it be finalised) to free the native detector.
    /// </summary>
    public sealed class ApriltagDetector : IDisposable
    {
        private readonly TagContext tagContext;
        private readonly object gate = new object();

        /// <summary>Worker threads used inside one detection. 0 = pick from the CPU count.</summary>
        public int threads = 0;
        /// <summary>
        /// Quad detection runs on an image this many times smaller. 2 is a good default for 1080p+ camera
        /// frames; corners are still refined at full resolution when <see cref="refineEdges"/> is on.
        /// </summary>
        public float quadDecimate = 2.0f;
        /// <summary>Gaussian blur sigma applied before quad detection (0 = none). Helps noisy images.</summary>
        public float quadSigma = 0.0f;
        public bool refineEdges = true;
        public double decodeSharpening = 0.25;

        /// <summary>
        /// Treat the image as gamma encoded (camera frames, Unity renders) and locate tag edges in linear light.
        /// Edges blurred in linear light and then gamma encoded look shifted toward the dark side, which makes
        /// tags look ~0.3-0.5 px small: a distance bias of about 1% per metre. Quads are still found and decoded
        /// on the original image, so detection rate is unaffected. Needs <see cref="refineEdges"/>.
        /// </summary>
        public bool linearizeInput = true;

        /// <summary>Black-square edge length in metres. 0 skips pose estimation.</summary>
        public double tagSize = 0.1651;

        /// <summary>Drop detections that needed more than this many corrected bits (the plugin decodes up to 2).</summary>
        public int maxHammingDistance = 1;
        /// <summary>Drop detections whose decode margin is below this. Real false positives are usually under ~30.</summary>
        public float minDecisionMargin = 25f;

        public ApriltagDetector(Family family, int maxDetections = 64)
        {
            tagContext = new TagContext(family, maxDetections);
            this.family = family;
        }

        public Family family { get; }

        /// <summary>
        /// Detects tags and appends them to <paramref name="results"/> (cleared first), sorted by id.
        /// Returns the number of tags found.
        /// </summary>
        public int Detect(in GrayImage image, in CameraIntrinsics intrinsics, List<TagDetection> results)
        {
            if (results == null)
                throw new ArgumentNullException(nameof(results));
            results.Clear();
            if (image.data == IntPtr.Zero)
                throw new ArgumentException("image has no data", nameof(image));

            var parameters = new DetectionParams
            {
                nthreads = (uint)(threads > 0 ? threads : DefaultThreadCount),
                refine_edges = refineEdges ? 1u : 0u,
                quad_decimate = quadDecimate,
                quad_sigma = quadSigma,
                decode_sharpening = decodeSharpening,
                image_width = image.width,
                image_height = image.height,
                image_stride = image.stride,
                image_data = image.data,
                tag_size = tagSize,
                camera_fx = intrinsics.fx,
                camera_fy = intrinsics.fy,
                camera_cx = intrinsics.cx,
                camera_cy = intrinsics.cy,
                debug = 0u,
                flip_y = image.bottomUp ? 1u : 0u,
                linearize = linearizeInput ? 1u : 0u,
            };

            lock (gate)
            {
                if (tagContext.IsClosed)
                    throw new ObjectDisposedException(nameof(ApriltagDetector));
                int count = tagContext.DetectWithPose(ref parameters);
                bool hasPose = tagSize > 0 && intrinsics.fx > 0 && intrinsics.fy > 0;
                for (int i = 0; i < count; i++)
                {
                    var raw = tagContext[i];
                    if (raw.hamming_distance > maxHammingDistance || raw.decision_margin < minDecisionMargin)
                        continue;
                    results.Add(Convert(raw, hasPose));
                }
            }
            return results.Count;
        }

        /// <summary>Detects tags in a CPU-readable R8 or Alpha8 texture. The texture is not modified.</summary>
        public int Detect(Texture2D texture, in CameraIntrinsics intrinsics, List<TagDetection> results)
        {
            if (texture.format != TextureFormat.R8 && texture.format != TextureFormat.Alpha8)
                throw new ArgumentException($"expected an R8 or Alpha8 texture, got {texture.format}", nameof(texture));
            var pixels = texture.GetPixelData<byte>(0);
            var image = GrayImage.FromNativeArray(pixels, texture.width, texture.height, texture.width, bottomUp: true);
            return Detect(image, intrinsics, results);
        }

        /// <summary>Allocating convenience overload, kept for the original API.</summary>
        public TagDetection[] Detect(Texture2D texture, CameraIntrinsics intrinsics)
        {
            var results = new List<TagDetection>();
            Detect(texture, intrinsics, results);
            return results.ToArray();
        }

        public void Dispose()
        {
            lock (gate)
            {
                tagContext.Dispose();
            }
        }

        private static int DefaultThreadCount => Mathf.Clamp(SystemInfo.processorCount / 2, 1, 4);

        private static TagDetection Convert(in Detection raw, bool hasPose)
        {
            var detection = new TagDetection
            {
                id = raw.id,
                hammingDistance = raw.hamming_distance,
                decisionMargin = raw.decision_margin,
                imageCenter = ToVector2(raw.image_pos),
                corner0 = ToVector2(raw.corner_0),
                corner1 = ToVector2(raw.corner_1),
                corner2 = ToVector2(raw.corner_2),
                corner3 = ToVector2(raw.corner_3),
                hasPose = hasPose,
                poseError = raw.error,
                alternatePoseError = raw.alt_error,
            };
            if (hasPose)
            {
                detection.pose = ToUnityPose(raw.rotation, raw.translation);
                if (!double.IsInfinity(raw.alt_error))
                    detection.alternatePose = ToUnityPose(raw.alt_rotation, raw.alt_translation);
            }
            return detection;
        }

        private static Vector2 ToVector2(in Vec2d v) => new Vector2((float)v.x, (float)v.y);

        /// <summary>
        /// apriltag camera space is x right, y down, z forward; Unity camera space is x right, y up,
        /// z forward. Mirroring y on both sides (S R S with S = diag(1, -1, 1)) keeps a proper rotation
        /// and turns apriltag's tag frame (x right, y down as printed, z into the tag) into x right,
        /// y up, z into the tag.
        /// </summary>
        internal static Pose ToUnityPose(in Mat3x3d r, in Vec3d t)
        {
            var m = Matrix4x4.identity;
            m.m00 = (float)r.a.x; m.m01 = (float)-r.a.y; m.m02 = (float)r.a.z;
            m.m10 = (float)-r.b.x; m.m11 = (float)r.b.y; m.m12 = (float)-r.b.z;
            m.m20 = (float)r.c.x; m.m21 = (float)-r.c.y; m.m22 = (float)r.c.z;
            return new Pose(new Vector3((float)t.x, (float)-t.y, (float)t.z), m.rotation);
        }
    }
}
