using Unity.Burst;
using Unity.Collections;
using UnityEngine;

namespace Yann.UnityApriltags
{
    [BurstCompile]
    internal static class TextureFlipper
    {
        public static void FlipY(Texture2D texture)
        {
            var data = texture.GetRawTextureData<byte>();
            var width = texture.width;
            var height = texture.height;
            FlipYInternal(ref data, width, height);
        }

        [BurstCompile]
        static void FlipYInternal(ref NativeArray<byte> data, int width, int height)
        {
            for (int y = 0; y < height / 2; y++)
            {
                int topRow = y * width;
                int bottomRow = (height - y - 1) * width;
                for (int x = 0; x < width; x++)
                {
                    int topIndex = topRow + x;
                    int bottomIndex = bottomRow + x;
                    byte temp = data[topIndex];
                    data[topIndex] = data[bottomIndex];
                    data[bottomIndex] = temp;
                }
            }
        }
    }
}
