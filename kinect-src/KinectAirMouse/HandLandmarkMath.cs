using System;

namespace KinectAirMouse
{
    public struct AiHandGesture
    {
        public int Count;
        public bool IndexOnly;
        public bool VGesture;
        public bool OpenPalm;
    }

    public static class HandLandmarkMath
    {
        // MediaPipe hand connections (21 landmarks).
        public static readonly int[,] Connections = new int[,]
        {
            {0,1},{1,2},{2,3},{3,4},
            {0,5},{5,6},{6,7},{7,8},
            {5,9},{9,10},{10,11},{11,12},
            {9,13},{13,14},{14,15},{15,16},
            {13,17},{17,18},{18,19},{19,20},{0,17}
        };

        public static HandLandmark PalmCenter(AiTrackedHand hand)
        {
            if (hand == null || hand.Points == null || hand.Points.Length < 21)
                return new HandLandmark(0.5, 0.5, 0.0);

            // Use the metacarpal heads more than the wrist; this point is less jumpy than landmark 0.
            int[] idx = { 0, 5, 9, 13, 17 };
            double x = 0, y = 0, z = 0;
            for (int i = 0; i < idx.Length; i++)
            {
                HandLandmark p = hand.Points[idx[i]];
                x += p.X; y += p.Y; z += p.Z;
            }
            return new HandLandmark(x / idx.Length, y / idx.Length, z / idx.Length);
        }

        /// <summary>
        /// Classifica um gesto de contato sem depender de os outros dedos estarem estendidos.
        /// Retorno: 0 = aberto/indefinido, 1 = indicador+médio próximos (clique esquerdo),
        /// 2 = indicador+médio+anelar agrupados (clique direito).
        /// As distâncias 2D e 3D são normalizadas pela largura aparente da palma.
        /// O Z do MediaPipe é relativo; estes ratios são heurísticos, não distâncias físicas.
        /// </summary>
        public static int ClassifyContactGesture(AiTrackedHand hand, out double pairRatio, out double tripleRatio)
        {
            pairRatio = Double.PositiveInfinity;
            tripleRatio = Double.PositiveInfinity;
            if (hand == null || hand.Points == null || hand.Points.Length < 21)
                return 0;

            HandLandmark[] p = hand.Points;
            // Contact detection uses only the fingertips involved in the gesture and the palm
            // reference; it does not require a successful five-finger extension classification.
            int[] required = { 5, 8, 12, 16, 17 };
            for (int i = 0; i < required.Length; i++)
            {
                HandLandmark q = p[required[i]];
                if (Double.IsNaN(q.X) || Double.IsNaN(q.Y) || Double.IsNaN(q.Z) ||
                    Double.IsInfinity(q.X) || Double.IsInfinity(q.Y) || Double.IsInfinity(q.Z))
                    return 0;
            }

            double palm2D = Math.Max(0.025, Distance2DScaled(p[5], p[17]));
            double palm3D = Math.Max(0.025, Distance3DScaled(p[5], p[17]));
            double pair2D = Distance2DScaled(p[8], p[12]) / palm2D;
            double pair3D = Distance3DScaled(p[8], p[12]) / palm3D;
            pairRatio = Math.Max(pair2D, pair3D);

            double d8_12_2D = Distance2DScaled(p[8], p[12]);
            double d8_16_2D = Distance2DScaled(p[8], p[16]);
            double d12_16_2D = Distance2DScaled(p[12], p[16]);
            double d8_12_3D = Distance3DScaled(p[8], p[12]);
            double d8_16_3D = Distance3DScaled(p[8], p[16]);
            double d12_16_3D = Distance3DScaled(p[12], p[16]);
            double max2D = Math.Max(d8_12_2D, Math.Max(d8_16_2D, d12_16_2D)) / palm2D;
            double max3D = Math.Max(d8_12_3D, Math.Max(d8_16_3D, d12_16_3D)) / palm3D;
            tripleRatio = Math.Max(max2D, max3D);

            // Give the three-fingertip cluster priority so it cannot be interpreted as a
            // left click at the same instant. Thresholds are initial values for hardware tuning.
            if (tripleRatio <= 0.30)
                return 2;
            if (pairRatio <= 0.24)
                return 1;
            return 0;
        }

        public static AiHandGesture Classify(AiTrackedHand hand)
        {
            AiHandGesture g = new AiHandGesture();
            if (hand == null || hand.Points == null || hand.Points.Length < 21)
                return g;

            HandLandmark[] p = hand.Points;
            bool index = Extended(p, 5, 6, 8);
            bool middle = Extended(p, 9, 10, 12);
            bool ring = Extended(p, 13, 14, 16);
            bool pinky = Extended(p, 17, 18, 20);
            bool thumb = ThumbExtended(p);

            // The intended left-click gesture is the index finger; an extended thumb
            // should not accidentally turn it into a two-finger action.
            g.IndexOnly = index && !middle && !ring && !pinky;
            double palmWidth = Distance(p[5], p[17]);
            double vSpread = Distance(p[8], p[12]);
            g.VGesture = index && middle && !ring && !pinky &&
                         palmWidth > 0.001 && vSpread > palmWidth * 0.34;
            g.OpenPalm = thumb && index && middle && ring && pinky;

            if (g.IndexOnly)
                g.Count = 1;
            else if (g.VGesture)
                g.Count = 2;
            else
                g.Count = (thumb ? 1 : 0) + (index ? 1 : 0) + (middle ? 1 : 0) +
                          (ring ? 1 : 0) + (pinky ? 1 : 0);
            return g;
        }

        private const double LandmarkYScale = 480.0 / 640.0;

        private static bool Extended(HandLandmark[] p, int mcp, int pip, int tip)
        {
            // Primary 2D classifier: preserve the existing behavior whenever it passes.
            double angle2D = AngleDegrees(p[mcp], p[pip], p[tip]);
            double wristToTip2D = Distance(p[0], p[tip]);
            double wristToPip2D = Distance(p[0], p[pip]);
            if (angle2D >= 148.0 && wristToTip2D > wristToPip2D * 1.08)
                return true;

            // MediaPipe X/Y are normalized independently by image width/height. Re-scale Y
            // to horizontal-image units before combining it with X and relative Z.
            // Only permit 3D fallback if the projected finger polyline is substantially
            // shorter than its 3D counterpart (candidate foreshortening), not on every 2D miss.
            double len2D = Distance2DScaled(p[mcp], p[pip]) + Distance2DScaled(p[pip], p[tip]);
            double len3D = Distance3DScaled(p[mcp], p[pip]) + Distance3DScaled(p[pip], p[tip]);
            if (len3D < 1e-6 || len2D / len3D >= 0.78)
                return false;

            double angle3D = AngleDegrees3DScaled(p[mcp], p[pip], p[tip]);
            double wristToTip3D = Distance3DScaled(p[0], p[tip]);
            double wristToPip3D = Distance3DScaled(p[0], p[pip]);
            return angle3D >= 148.0 && wristToTip3D > wristToPip3D * 1.08;
        }

        private static double AngleDegrees3DScaled(HandLandmark a, HandLandmark b, HandLandmark c)
        {
            double ax = a.X - b.X, ay = (a.Y - b.Y) * LandmarkYScale, az = a.Z - b.Z;
            double cx = c.X - b.X, cy = (c.Y - b.Y) * LandmarkYScale, cz = c.Z - b.Z;
            double la = Math.Sqrt(ax * ax + ay * ay + az * az);
            double lc = Math.Sqrt(cx * cx + cy * cy + cz * cz);
            if (la < 1e-7 || lc < 1e-7) return 0.0;
            double cos = (ax * cx + ay * cy + az * cz) / (la * lc);
            cos = Math.Max(-1.0, Math.Min(1.0, cos));
            return Math.Acos(cos) * 180.0 / Math.PI;
        }

        private static double Distance2DScaled(HandLandmark a, HandLandmark b)
        {
            double dx = a.X - b.X;
            double dy = (a.Y - b.Y) * LandmarkYScale;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private static double Distance3DScaled(HandLandmark a, HandLandmark b)
        {
            double dx = a.X - b.X;
            double dy = (a.Y - b.Y) * LandmarkYScale;
            double dz = a.Z - b.Z;
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        private static bool ThumbExtended(HandLandmark[] p)
        {
            double angle = AngleDegrees(p[2], p[3], p[4]);
            double width = Distance(p[5], p[17]);
            return angle >= 132.0 && width > 0.001 &&
                   Distance(p[4], p[5]) > width * 0.34 &&
                   Distance(p[0], p[4]) > Distance(p[0], p[2]) * 1.04;
        }

        private static double AngleDegrees(HandLandmark a, HandLandmark b, HandLandmark c)
        {
            // 2D landmarks are used for finger state; z is less stable under hand rotation.
            double ax = a.X - b.X, ay = a.Y - b.Y;
            double cx = c.X - b.X, cy = c.Y - b.Y;
            double la = Math.Sqrt(ax * ax + ay * ay);
            double lc = Math.Sqrt(cx * cx + cy * cy);
            if (la < 1e-7 || lc < 1e-7) return 0.0;
            double cos = (ax * cx + ay * cy) / (la * lc);
            cos = Math.Max(-1.0, Math.Min(1.0, cos));
            return Math.Acos(cos) * 180.0 / Math.PI;
        }

        private static double Distance(HandLandmark a, HandLandmark b)
        {
            double dx = a.X - b.X, dy = a.Y - b.Y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        public static byte[] BuildDebugMask(AiTrackedHand hand, int size)
        {
            byte[] image = new byte[size * size];
            if (hand == null || hand.Points == null || hand.Points.Length < 21 || size < 8)
                return image;

            double minX = 1, minY = 1, maxX = 0, maxY = 0;
            foreach (HandLandmark p in hand.Points)
            {
                minX = Math.Min(minX, p.X); minY = Math.Min(minY, p.Y);
                maxX = Math.Max(maxX, p.X); maxY = Math.Max(maxY, p.Y);
            }
            double w = Math.Max(0.02, maxX - minX);
            double h = Math.Max(0.02, maxY - minY);
            double scale = (size - 14.0) / Math.Max(w, h);
            double ox = (size - w * scale) / 2.0;
            double oy = (size - h * scale) / 2.0;
            int[] xs = new int[21], ys = new int[21];
            for (int i = 0; i < 21; i++)
            {
                xs[i] = Clamp((int)Math.Round(ox + (hand.Points[i].X - minX) * scale), 0, size - 1);
                ys[i] = Clamp((int)Math.Round(oy + (hand.Points[i].Y - minY) * scale), 0, size - 1);
            }
            for (int i = 0; i < Connections.GetLength(0); i++)
                DrawLine(image, size, xs[Connections[i, 0]], ys[Connections[i, 0]],
                         xs[Connections[i, 1]], ys[Connections[i, 1]], 180);
            for (int i = 0; i < 21; i++)
                DrawDisc(image, size, xs[i], ys[i], 2, 255);
            return image;
        }

        private static void DrawLine(byte[] image, int size, int x0, int y0, int x1, int y1, byte color)
        {
            int dx = Math.Abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
            int dy = -Math.Abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
            int err = dx + dy;
            while (true)
            {
                if (x0 >= 0 && x0 < size && y0 >= 0 && y0 < size)
                    image[y0 * size + x0] = color;
                if (x0 == x1 && y0 == y1) break;
                int e2 = 2 * err;
                if (e2 >= dy) { err += dy; x0 += sx; }
                if (e2 <= dx) { err += dx; y0 += sy; }
            }
        }

        private static void DrawDisc(byte[] image, int size, int cx, int cy, int r, byte color)
        {
            for (int y = -r; y <= r; y++)
                for (int x = -r; x <= r; x++)
                    if (x * x + y * y <= r * r)
                    {
                        int px = cx + x, py = cy + y;
                        if (px >= 0 && px < size && py >= 0 && py < size)
                            image[py * size + px] = color;
                    }
        }

        private static int Clamp(int n, int min, int max)
        {
            return Math.Max(min, Math.Min(max, n));
        }
    }
}
