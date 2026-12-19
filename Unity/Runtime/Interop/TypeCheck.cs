using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using Yann.UnityApriltags.Interop;

namespace Yann.UnityApriltags.Assets.UnityAprilTags.Runtime.Interop
{
    internal class TypeCheck
    {

        public static void Check()
        {
            CheckUnmanaged<int>();
            CheckUnmanaged<float>();
            CheckUnmanaged<double>();
            CheckUnmanaged<bool>();
            CheckUnmanaged<byte>();
            CheckUnmanaged<short>();
            CheckUnmanaged<long>();
            CheckUnmanaged<sbyte>();
            CheckUnmanaged<ushort>();
            CheckUnmanaged<uint>();
            CheckUnmanaged<ulong>();
            CheckUnmanaged<Detection>();
            CheckUnmanaged<DetectionParams>();
            CheckUnmanaged<Vec2d>();
            CheckUnmanaged<Vec3d>();
            CheckUnmanaged<Mat3x3d>();
        }
        private unsafe static void CheckUnmanaged<T>() where T : unmanaged { }
    }
}
