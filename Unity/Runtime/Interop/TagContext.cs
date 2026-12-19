using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;

namespace Yann.UnityApriltags.Interop
{
    internal sealed class TagContext : SafeHandleZeroOrMinusOneIsInvalid
    {
        private NativeArray<Detection> detection_buffer;

        private static int FamilyIdxOf(Family family)
        {
            switch (family)
            {
                case Family.Tag16h5: return 0;
                case Family.Tag25h9: return 1;
                case Family.Tag36h10: return 2;
                case Family.Tag36h11: return 3;
                case Family.TagCircle21h7: return 4;
                case Family.TagCircle49h12: return 5;
                case Family.TagCustom48h12: return 6;
                case Family.TagStandard41h12: return 7;
                case Family.TagStandard52h13: return 8;
                default: throw new ArgumentOutOfRangeException(nameof(family), family, null);
            }
        }

        public TagContext(Family family, int max_detections) : base(true)
        {
            IntPtr result = _Create(FamilyIdxOf(family));
            if (result == IntPtr.Zero)
            {
                throw new Exception($"Failed to create AprilTag context for family {family}");
            }
            handle = result;
            detection_buffer = new NativeArray<Detection>(max_detections, Allocator.Persistent, NativeArrayOptions.UninitializedMemory);
        }

        protected override bool ReleaseHandle()
        {
            _Destroy(this.handle);
            detection_buffer.Dispose();
            return true;
        }

        public unsafe NativeSlice<Detection> DetectWithPose(ref DetectionParams _params)
        {
            int num_detections = _DetectWithPose(this.handle, ref _params, NativeArrayUnsafeUtility.GetUnsafePtr(this.detection_buffer), this.detection_buffer.Length);
            return this.detection_buffer.Slice(0, num_detections);
        }

        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_Create")]
        private static extern IntPtr _Create(int family_idx);
        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_Destroy")]
        private static extern void _Destroy(IntPtr ctx);
        [DllImport(Config.LibraryName, EntryPoint = "UnityAprilTags_DetectWithPose")]
        private static unsafe extern int _DetectWithPose(IntPtr ctx, ref DetectionParams _params, void* detections, int max_detections);
    }
}
