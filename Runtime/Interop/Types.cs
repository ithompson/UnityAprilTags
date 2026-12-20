using System;
using System.Runtime.InteropServices;

namespace Yann.UnityApriltags.Interop
{
    // Layouts must match UnityAprilTags.h; tests/smoke_test.c asserts the native
    // offsets. Bump ApiVersion together with UNITY_APRILTAGS_API_VERSION.
    internal static class Native
    {
        public const int ApiVersion = 4;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct DetectionParams
    {
        public uint nthreads;
        public uint refine_edges;
        public float quad_decimate;
        public float quad_sigma;
        public double decode_sharpening;

        public int image_width;
        public int image_height;
        public int image_stride;
        public IntPtr image_data;

        public double tag_size;

        public double camera_fx;
        public double camera_fy;
        public double camera_cx;
        public double camera_cy;

        public uint debug;
        public uint flip_y;
        public uint linearize;
        public uint reserved;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct Vec2d
    {
        public double x;
        public double y;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct Vec3d
    {
        public double x;
        public double y;
        public double z;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct Mat3x3d
    {
        public Vec3d a;
        public Vec3d b;
        public Vec3d c;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct Detection
    {
        public int id;
        public int hamming_distance;
        public float decision_margin;
        public Vec2d image_pos;
        public Vec2d corner_0;
        public Vec2d corner_1;
        public Vec2d corner_2;
        public Vec2d corner_3;

        public Mat3x3d rotation;
        public Vec3d translation;
        public double error;

        public Mat3x3d alt_rotation;
        public Vec3d alt_translation;
        public double alt_error;
    }
}
