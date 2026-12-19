using System;
using Unity.Collections.LowLevel.Unsafe;
using UnityEngine;
using Yann.UnityApriltags.Interop;

namespace Yann.UnityApriltags
{
    public enum Family
    {
        Tag16h5,
        Tag25h9,
        Tag36h10,
        Tag36h11,
        TagCircle21h7,
        TagCircle49h12,
        TagCustom48h12,
        TagStandard41h12,
        TagStandard52h13,
    }

    public struct CameraIntrinsics
    {
        public double fx, fy, cx, cy;
    }

    public class TagDetection
    {
        public int id;
        public int hammingDistance;
        public float decisionMargin;
        public Vector2 imageCenter;
        public Vector2[] imageCorners;
        public Vector3 cameraSpacePosition;
        public Quaternion cameraSpaceRotation;
    }

    public class ApriltagDetector
    {
        private readonly TagContext tagContext;

        public uint num_threads = 1;
        public bool refine_edges = true;
        public float quad_decimate = 2.0f;
        public float quad_sigma = 0.0f;
        public double decode_sharpening = 0.25;

        public double tag_size = 0.1905;

        public ApriltagDetector(Family family, int max_detections)
        {
            tagContext = new TagContext(family, max_detections);
        }

        public TagDetection[] Detect(Texture2D image, CameraIntrinsics intrinsics)
        {
            TextureFlipper.FlipY(image);
            IntPtr image_data;
            unsafe
            {
                image_data = new IntPtr(image.GetRawTextureData<byte>().GetUnsafePtr());
            }
            DetectionParams detectionParams = new DetectionParams
            {
                nthreads = num_threads,
                refine_edges = refine_edges ? 1u : 0u,
                quad_decimate = quad_decimate,
                quad_sigma = quad_sigma,
                decode_sharpening = decode_sharpening,
                image_width = image.width,
                image_height = image.height,
                image_stride = image.width,
                image_data = image_data,
                tag_size = tag_size,
                camera_fx = intrinsics.fx,
                camera_fy = intrinsics.fy,
                camera_cx = intrinsics.cx,
                camera_cy = intrinsics.cy,
                debug = 0u,
            };
            var raw_detections = tagContext.DetectWithPose(ref detectionParams);
            TagDetection[] detections = new TagDetection[raw_detections.Length];
            for (int i = 0; i < raw_detections.Length; i++)
            {
                var raw_detection = raw_detections[i];
                var rotationMatrix = Matrix4x4.identity;
                rotationMatrix.m00 = (float)raw_detection.rotation.a.x;
                rotationMatrix.m01 = (float)raw_detection.rotation.a.y;
                rotationMatrix.m02 = (float)raw_detection.rotation.a.z;
                rotationMatrix.m10 = (float)raw_detection.rotation.b.x;
                rotationMatrix.m11 = (float)raw_detection.rotation.b.y;
                rotationMatrix.m12 = (float)raw_detection.rotation.b.z;
                rotationMatrix.m20 = (float)raw_detection.rotation.c.x;
                rotationMatrix.m21 = (float)raw_detection.rotation.c.y;
                rotationMatrix.m22 = (float)raw_detection.rotation.c.z;

                // Flip the rotation matrix to match Unity's coordinate system
                var eulerRotation = rotationMatrix.rotation.eulerAngles;
                var rotation = Quaternion.Euler(-eulerRotation.x, eulerRotation.y, -eulerRotation.z);

                detections[i] = new TagDetection
                {
                    id = raw_detection.id,
                    hammingDistance = raw_detection.hamming_distance,
                    decisionMargin = raw_detection.decision_margin,
                    imageCenter = new Vector2((float)raw_detection.image_pos.x, (float)raw_detection.image_pos.y),
                    imageCorners = new Vector2[]
                    {
                        new((float)raw_detection.corner_0.x, (float)raw_detection.corner_0.y),
                        new((float)raw_detection.corner_1.x, (float)raw_detection.corner_1.y),
                        new((float)raw_detection.corner_2.x, (float)raw_detection.corner_2.y),
                        new((float)raw_detection.corner_3.x, (float)raw_detection.corner_3.y),
                    },
                    cameraSpacePosition = new Vector3((float)raw_detection.translation.x, -(float)raw_detection.translation.y, (float)raw_detection.translation.z),
                    cameraSpaceRotation = rotation
                };
            }
            return detections;
        }
    }

}
