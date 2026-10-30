using System;
using Microsoft.Kinect;

namespace KinectAirMouse
{
    /// <summary>
    /// Reusable depth/mapping snapshot tied to exactly one RGB frame submitted to MediaPipe.
    /// The ring is reused to avoid per-frame multi-megabyte allocations.
    /// </summary>
    internal sealed class AiDepthSnapshot
    {
        public const int ColorPixelCount = 640 * 480;
        public const int DepthPixelCount = 320 * 240;

        public readonly int[] ColorToDepthIndex = new int[ColorPixelCount];
        public readonly ushort[] DepthMm = new ushort[DepthPixelCount];
        public int FrameId { get; private set; } = -1;
        public bool IsValid { get; private set; }

        public void Capture(int frameId, int[] colorToDepthIndex, DepthImagePixel[] depthPixels, bool lookupValid)
        {
            FrameId = -1;
            IsValid = false;
            if (!lookupValid || colorToDepthIndex == null || depthPixels == null ||
                colorToDepthIndex.Length != ColorPixelCount || depthPixels.Length != DepthPixelCount)
            {
                FrameId = frameId;
                return;
            }

            Buffer.BlockCopy(colorToDepthIndex, 0, ColorToDepthIndex, 0, ColorPixelCount * sizeof(int));
            for (int i = 0; i < DepthPixelCount; i++)
            {
                int d = depthPixels[i].Depth;
                DepthMm[i] = (ushort)(d <= 0 ? 0 : (d >= UInt16.MaxValue ? UInt16.MaxValue : d));
            }

            // Publish metadata only after both buffers have been copied.
            FrameId = frameId;
            IsValid = true;
        }

        public void Invalidate(int frameId)
        {
            FrameId = frameId;
            IsValid = false;
        }
    }
}
