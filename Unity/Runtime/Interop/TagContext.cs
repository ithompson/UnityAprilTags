using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

namespace Yann.UnityApriltags.Interop
{
    /// <summary>
    /// Owns one native detector. Not thread safe: callers serialise access (ApriltagDetector locks).
    /// </summary>
    internal sealed class TagContext : SafeHandleZeroOrMinusOneIsInvalid
    {
        // Managed (not NativeArray) so the finalizer thread can release the handle safely.
        private readonly Detection[] detectionBuffer;

        public TagContext(Family family, int maxDetections) : base(true)
        {
            if (maxDetections <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxDetections), maxDetections, "must be positive");

            int nativeVersion;
            try
            {
                nativeVersion = _GetApiVersion();
            }
            catch (EntryPointNotFoundException)
            {
                nativeVersion = 1;
            }
            if (nativeVersion != Native.ApiVersion)
                throw new InvalidOperationException(
                    $"UnityAprilTags native library has API version {nativeVersion}, the C# bindings need {Native.ApiVersion}. Rebuild or update the plugin binaries.");

            IntPtr result = _Create((int)family);
            if (result == IntPtr.Zero)
                throw new InvalidOperationException($"Failed to create AprilTag context for family {family}");
            SetHandle(result);
            detectionBuffer = new Detection[maxDetections];
        }

        public int Capacity => detectionBuffer.Length;

        public Detection this[int index] => detectionBuffer[index];

        protected override bool ReleaseHandle()
        {
            _Destroy(handle);
            return true;
        }

        /// <summary>Runs detection; results are readable through the indexer until the next call.</summary>
        public unsafe int DetectWithPose(ref DetectionParams parameters)
        {
            fixed (Detection* buffer = detectionBuffer)
            {
                return _DetectWithPose(handle, ref parameters, buffer, detectionBuffer.Length);
            }
        }

        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_GetApiVersion")]
        private static extern int _GetApiVersion();
        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_Create")]
        private static extern IntPtr _Create(int family_idx);
        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_Destroy")]
        private static extern void _Destroy(IntPtr ctx);
        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_DetectWithPose")]
        private static extern unsafe int _DetectWithPose(IntPtr ctx, ref DetectionParams parameters, Detection* detections, int max_detections);
    }
}
