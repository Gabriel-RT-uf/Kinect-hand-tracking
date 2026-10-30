using System;
using System.Diagnostics;
using Microsoft.Kinect;

namespace KinectAirMouse
{
    public sealed class FingerAnalysis
    {
        public bool HandFound { get; internal set; }
        public int Count { get; internal set; }
        public int Peaks { get; internal set; }
        public double Confidence { get; internal set; }
        public int ValidPixels { get; internal set; }
        public int HandDepthMm { get; internal set; }
        public int RoiRadius { get; internal set; }
        public int SkinPixels { get; internal set; }
        public bool SkinGating { get; internal set; }
        public bool UsedColorFallback { get; internal set; }
        public double PalmRadiusPx { get; internal set; }
        public int PalmX { get; internal set; }
        public int PalmY { get; internal set; }
        public int TipX { get; internal set; }
        public int TipY { get; internal set; }
        public byte[] DebugMask { get; internal set; }
        public string Reason { get; internal set; }

        // --- rastreamento do braço por depth + PlayerIndex (v12) ---
        /// <summary>+1 = mão direita do usuário, -1 = esquerda (pela geometria, não pelo joint).</summary>
        public int Side { get; internal set; }
        /// <summary>Mão dentro da zona cega do sensor (&lt;0,8 m): posição estimada pelo antebraço.</summary>
        public bool BlindZone { get; internal set; }
        public bool ForearmValid { get; internal set; }
        public int ForearmX { get; internal set; }
        public int ForearmY { get; internal set; }
        public int ForearmDepthMm { get; internal set; }
        /// <summary>Ponta do braço em mm no referencial do depth (para continuidade entre frames).</summary>
        public double TipMmX { get; internal set; }
        public double TipMmY { get; internal set; }
        public double TipMmZ { get; internal set; }

        internal void Reset()
        {
            HandFound = false; Count = 0; Peaks = 0; Confidence = 0;
            ValidPixels = 0; HandDepthMm = 0; RoiRadius = 0;
            SkinPixels = 0; SkinGating = false; UsedColorFallback = false;
            PalmRadiusPx = 0; PalmX = 0; PalmY = 0; TipX = 0; TipY = 0;
            DebugMask = null; Reason = "";
            Side = 0; BlindZone = false; ForearmValid = false;
            ForearmX = ForearmY = ForearmDepthMm = 0;
            TipMmX = TipMmY = TipMmZ = 0;
        }
    }

    /// <summary>
    /// Detector híbrido Kinect v1:
    /// 1) skeleton localiza a mão;
    /// 2) depth temporal segmenta a superfície;
    /// 3) RGB ajuda a rejeitar tecido/torso;
    /// 4) se o depth daquela região estiver inválido (muito perto, sombra IR, etc.),
    ///    cai automaticamente para uma silhueta 2D por cor;
    /// 5) a geometria radial estima as pontas.
    ///
    /// A contagem de dedos continua sendo uma estimativa: o Kinect v1 não entrega joints
    /// das falanges/das pontas dos dedos.
    /// </summary>
    public static partial class FingerDetector
    {
        /// <summary>ROI máximo (px do depth). O ROI real escala com a distância (ver AnalyzeDepth).</summary>
        public const int RoiRadius = 52;
        /// <summary>Lado fixo (px) do preview da máscara, independente do ROI.</summary>
        public const int DebugSize = 105;

        private const double DepthFocalPx = 285.63;     // foco do depth 320x240
        private const double ColorFocalPx = 525.0;      // foco do RGB 640x480
        private const double RoiHalfMm = 190.0;
        private const int MinRoi = 16;
        private const int NearBandMm = 55;
        private const int FarBandMm = 90;
        private const double ExpectedPalmRadiusMm = 42.0;
        private const double TypicalHandAreaMm2 = 11000.0;

        // Ajustes dos dedos (validados em mãos sintéticas a 1,0 / 1,5 / 2,0 m).
        // Ponta de dedo = pico do perfil radial >= PeakThresholdK * raio da palma,
        // com proeminência >= PeakProminenceK * raio da palma.
        private const double PeakThresholdK = 1.7;
        private const double PeakProminenceK = 0.40;

        private static ColorImagePoint[] _depthToColor;
        private static bool _depthToColorValid;
        private static int[] _queueBuf = new int[1];
        private static int[] _dtBuf = new int[1];
        private static readonly int[] _hist = new int[360];

        private static int[] Pool(ref int[] buf, int n)
        {
            if (buf.Length < n) buf = new int[n];
            return buf;
        }
        private const int Samples = 144;
        private const int MinRadius = 3;
        private const int MaxRadius = RoiRadius - 2;

        private struct SkinModel
        {
            public bool Enabled;
            public double MeanRn;
            public double MeanGn;
            public double MeanBrightness;
        }

        public static FingerAnalysis Analyze(
            DepthImagePixel[] depthPixels,
            int width,
            int height,
            DepthImageFormat depthFormat,
            SkeletonPoint hand,
            SkeletonPoint wrist,
            CoordinateMapper mapper,
            DepthTemporalBuffer temporal,
            byte[] colorPixels,
            int colorWidth,
            int colorHeight,
            bool useColorAssist,
            bool allowColorFallback)
        {
            // Mapeia depth->cor UMA vez por frame (o v9 chamava o SDK por pixel: ~8 mil chamadas/frame).
            _depthToColorValid = false;
            if (useColorAssist && colorPixels != null && mapper != null && depthPixels != null)
            {
                try
                {
                    if (_depthToColor == null || _depthToColor.Length != depthPixels.Length)
                        _depthToColor = new ColorImagePoint[depthPixels.Length];
                    mapper.MapDepthFrameToColorFrame(
                        depthFormat, depthPixels,
                        ColorImageFormat.RgbResolution640x480Fps30, _depthToColor);
                    _depthToColorValid = true;
                }
                catch (Exception ex)
                {
                    _depthToColorValid = false;
                    Trace.WriteLine("Arco: falha no mapeamento depth→RGB do detector legado: " + ex.Message);
                }
            }

            FingerAnalysis result = AnalyzeDepth(
                width, height, depthFormat, hand, wrist, mapper, temporal,
                colorPixels, colorWidth, colorHeight, useColorAssist);

            if (!useColorAssist || !allowColorFallback || (result.HandFound && result.Confidence >= 0.46))
                return result;

            // Fallback especialmente útil quando a mão está ~0,8 m e o Kinect não fornece
            // depth válido para aquela superfície, ou quando o depth gerou um candidato
            // fraco/ambíguo que pode ser camiseta, braço ou ruído.
            FingerAnalysis colorFallback = AnalyzeColorFallback(
                hand, wrist, mapper, colorPixels, colorWidth, colorHeight);

            if (colorFallback.HandFound && colorFallback.Confidence > result.Confidence)
                return colorFallback;

            return result;
        }

        private static FingerAnalysis AnalyzeDepth(
            int width,
            int height,
            DepthImageFormat depthFormat,
            SkeletonPoint hand,
            SkeletonPoint wrist,
            CoordinateMapper mapper,
            DepthTemporalBuffer temporal,
            byte[] colorPixels,
            int colorWidth,
            int colorHeight,
            bool useColorAssist)
        {
            FingerAnalysis empty = new FingerAnalysis();
            if (mapper == null || temporal == null || temporal.FrameCount == 0)
            {
                empty.Reason = "sem depth";
                return empty;
            }

            DepthImagePoint hp = mapper.MapSkeletonPointToDepthPoint(hand, depthFormat);
            DepthImagePoint wp = mapper.MapSkeletonPointToDepthPoint(wrist, depthFormat);

            int cx = hp.X;
            int cy = hp.Y;
            if (cx < -20 || cy < -20 || cx >= width + 20 || cy >= height + 20)
            {
                empty.Reason = "mão fora do quadro";
                return empty;
            }

            // 1) ROI proporcional à distância (v9 usava 52 px fixos e descartava a mão a <52 px da borda).
            int jointMm = ClampInt((int)Math.Round(hand.Z * 1000.0), 700, 4000);
            int roiR = ClampInt((int)Math.Round(RoiHalfMm * DepthFocalPx / jointMm), MinRoi, RoiRadius);
            empty.RoiRadius = roiR;

            // 2) Profundidade da mão = superfície MAIS PRÓXIMA do sensor perto do joint
            //    (o joint cai no antebraço/camisa; a mão estendida é o que está mais perto).
            double unknownRatio;
            int handDepth = NearestSurfaceDepth(temporal, cx, cy, roiR, jointMm, out unknownRatio);
            if (handDepth <= 0)
            {
                empty.Reason = unknownRatio > 0.5
                    ? "depth desconhecido na mão (<0,8 m, sombra de IR ou sol)"
                    : "nenhuma superfície na região da mão";
                return empty;
            }
            empty.HandDepthMm = handDepth;
            double pxPerMm = DepthFocalPx / handDepth;

            SkinModel skin = BuildSkinModel(colorPixels, colorWidth, colorHeight, mapper, hp);
            bool skinGating = useColorAssist && skin.Enabled && _depthToColorValid;

            int size = roiR * 2 + 1;
            bool[,] mask = new bool[size, size];
            bool[,] component = new bool[size, size];

            double dirX = hp.X - wp.X;
            double dirY = hp.Y - wp.Y;
            double dirLen = Math.Sqrt(dirX * dirX + dirY * dirY);
            if (dirLen < 3.0)
            {
                dirX = 0.0;
                dirY = -1.0;
                dirLen = 1.0;
            }
            dirX /= dirLen;
            dirY /= dirLen;

            double behindLimit = Math.Max(5.0, 70.0 * pxPerMm);
            double centerExempt = Math.Max(3.0, 0.12 * roiR);

            int skinPixels = 0;

            for (int dy = -roiR; dy <= roiR; dy++)
            {
                int y = cy + dy;
                if (y < 0 || y >= height)
                    continue;

                for (int dx = -roiR; dx <= roiR; dx++)
                {
                    int x = cx + dx;
                    if (x < 0 || x >= width)
                        continue;

                    double rr = Math.Sqrt(dx * dx + dy * dy);
                    if (rr > roiR)
                        continue;

                    double along = dx * dirX + dy * dirY;
                    if (along < -behindLimit)
                        continue;

                    int d = temporal.GetMm(x, y);
                    if (d <= 0 || d < handDepth - NearBandMm || d > handDepth + FarBandMm)
                        continue;

                    bool skinOk = false;
                    if (_depthToColorValid)
                    {
                        ColorImagePoint cp = _depthToColor[y * width + x];
                        if (cp.X >= 0 && cp.Y >= 0 && cp.X < colorWidth && cp.Y < colorHeight)
                        {
                            int off = (cp.Y * colorWidth + cp.X) * 4;
                            if (off + 2 < colorPixels.Length)
                            {
                                byte b = colorPixels[off];
                                byte g = colorPixels[off + 1];
                                byte r = colorPixels[off + 2];
                                skinOk = IsLikelySkin(r, g, b) || MatchesAdaptiveSkin(r, g, b, skin);
                            }
                        }
                    }

                    // Não deixa a máscara de cor bloquear a palma em iluminação ruim.
                    bool ok = !skinGating || skinOk || rr < centerExempt;
                    if (!ok)
                        continue;

                    mask[dy + roiR, dx + roiR] = true;
                    if (skinOk) skinPixels++;
                }
            }

            FillTinyHoles(mask, size);
            RemoveIsolatedPixels(mask, size);

            empty.SkinPixels = skinPixels;
            empty.SkinGating = skinGating;

            // 3) Em vez de confiar em uma única semente próxima do joint, avalia
            //    TODOS os componentes da máscara e escolhe a hipótese mais parecida com
            //    uma mão. Isso reduz muito o risco de o joint cair em camiseta/antebraço.
            int cont = 18 + handDepth / 100;
            DepthComponentSelection selection = FindBestDepthComponent(
                mask, size, cx, cy, roiR, handDepth, pxPerMm,
                Math.Max(1.0, ExpectedPalmRadiusMm * pxPerMm),
                dirX, dirY, cont,
                colorPixels, colorWidth, colorHeight, skin, skinGating, temporal);

            if (!selection.Found)
            {
                empty.Reason = "nenhuma região de mão plausível";
                empty.DebugMask = BuildDebugMask(mask, null, size);
                return empty;
            }
            if (selection.Score < 0.56)
            {
                empty.Reason = "candidato fraco (centro/forma/cor)";
                empty.DebugMask = BuildDebugMask(mask, null, size);
                return empty;
            }

            int[] queue = Pool(ref _queueBuf, size * size);
            int head = 0, tail = 0;
            queue[tail++] = selection.SeedY * size + selection.SeedX;
            component[selection.SeedY, selection.SeedX] = true;
            int componentPixels = 0;
            double sumX = 0.0, sumY = 0.0;

            while (head < tail)
            {
                int p = queue[head++];
                int y = p / size;
                int x = p - y * size;
                componentPixels++;
                sumX += x;
                sumY += y;
                int dp = temporal.GetMm(cx - roiR + x, cy - roiR + y);

                for (int oy = -1; oy <= 1; oy++)
                {
                    for (int ox = -1; ox <= 1; ox++)
                    {
                        if (ox == 0 && oy == 0)
                            continue;

                        int nx = x + ox;
                        int ny = y + oy;
                        if (nx < 0 || ny < 0 || nx >= size || ny >= size)
                            continue;
                        if (!mask[ny, nx] || component[ny, nx])
                            continue;

                        int dq = temporal.GetMm(cx - roiR + nx, cy - roiR + ny);
                        if (dq > 0 && dp > 0 && Math.Abs(dq - dp) > cont)
                            continue;

                        component[ny, nx] = true;
                        queue[tail++] = ny * size + nx;
                    }
                }
            }

            empty.ValidPixels = componentPixels;
            empty.DebugMask = BuildDebugMask(mask, component, size);

            // 5) A região precisa PARECER uma mão (área em mm²), senão é camisa/corpo/ruído.
            double areaMm2 = componentPixels / (pxPerMm * pxPerMm);
            if (componentPixels < 20 || areaMm2 < 2500.0)
            {
                empty.Reason = "região pequena demais para ser mão";
                return empty;
            }
            if (areaMm2 > 42000.0)
            {
                empty.Reason = "região grande demais (corpo/camiseta), ignorada";
                return empty;
            }

            // 6) Centro da palma = círculo inscrito máximo (transformada de distância).
            double centerX, centerY;
            double palmR = FindPalm(component, size, out centerX, out centerY);
            double expectedPalmPx = ExpectedPalmRadiusMm * pxPerMm;
            if (palmR < 0.45 * expectedPalmPx || palmR > 2.3 * expectedPalmPx)
            {
                empty.Reason = "formato não parece uma mão";
                return empty;
            }
            int palmRadius = Math.Max(3, (int)Math.Round(palmR));

            // 7) Direção do antebraço: pulso do skeleton se estiver longe o bastante da palma;
            //    senão (mão apontada para o sensor) usa centroide -> palma.
            double fdx = hp.X - wp.X;
            double fdy = hp.Y - wp.Y;
            double flen = Math.Sqrt(fdx * fdx + fdy * fdy);
            if (flen >= 1.5 * palmR)
            {
                dirX = fdx / flen;
                dirY = fdy / flen;
            }
            else
            {
                double ddx = centerX - sumX / componentPixels;
                double ddy = centerY - sumY / componentPixels;
                double dl = Math.Sqrt(ddx * ddx + ddy * ddy);
                if (dl < 0.5) { dirX = 0.0; dirY = -1.0; }
                else { dirX = ddx / dl; dirY = ddy / dl; }
            }

            // Corta o antebraço logo atrás da palma.
            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    if (!component[y, x])
                        continue;
                    double proj = (x - centerX) * dirX + (y - centerY) * dirY;
                    if (proj < -1.25 * palmR)
                        component[y, x] = false;
                }
            }

            double confidence;
            int count;
            int peaks;
            int tipX;
            int tipY;

            AnalyzeRadial(
                component, centerX, centerY, palmRadius,
                dirX, dirY, size,
                out count, out peaks, out confidence, out tipX, out tipY);

            // Confiança = quão plausível é a região como mão (tamanho e raio da palma).
            // Não depende de quantos dedos estão abertos (no v9 punho/1 dedo tinham confiança baixa).
            double areaScore = Trap(areaMm2 / TypicalHandAreaMm2, 0.25, 0.6, 3.2, 3.9);
            double palmScore = Trap(palmR / expectedPalmPx, 0.45, 0.75, 1.7, 2.3);
            double selectedSkinRatio = componentPixels > 0
                ? selection.SkinPixels / (double)componentPixels
                : 0.0;
            double colorScore = skinGating
                ? (0.65 + 0.35 * Math.Min(1.0, selectedSkinRatio / 0.30))
                : 1.0;
            confidence = Math.Min(selection.Score, areaScore * palmScore * colorScore);

            FingerAnalysis result = new FingerAnalysis
            {
                HandFound = confidence >= 0.52 && selection.Score >= 0.56,
                Count = Math.Min(5, Math.Max(0, count)),
                Peaks = peaks,
                Confidence = confidence,
                ValidPixels = componentPixels,
                HandDepthMm = handDepth,
                RoiRadius = roiR,
                SkinPixels = selection.SkinPixels,
                SkinGating = skinGating,
                UsedColorFallback = false,
                PalmRadiusPx = palmRadius,
                PalmX = (int)Math.Round(cx - roiR + centerX),
                PalmY = (int)Math.Round(cy - roiR + centerY),
                TipX = peaks > 0 ? cx - roiR + tipX : 0,
                TipY = peaks > 0 ? cy - roiR + tipY : 0,
                DebugMask = BuildDebugMask(mask, component, size),
                Reason = confidence >= 0.52 && selection.Score >= 0.56 ? "ok" : "região pouco plausível como mão"
            };

            return result;
        }

        private struct DepthComponentSelection
        {
            public bool Found;
            public int SeedX;
            public int SeedY;
            public int Pixels;
            public int SkinPixels;
            public double Score;
        }

        private static DepthComponentSelection FindBestDepthComponent(
            bool[,] mask,
            int size,
            int centerX,
            int centerY,
            int roiR,
            int handDepth,
            double pxPerMm,
            double expectedPalmRadiusPx,
            double dirX,
            double dirY,
            int continuityMm,
            byte[] colorPixels,
            int colorWidth,
            int colorHeight,
            SkinModel skin,
            bool skinGating,
            DepthTemporalBuffer temporal)
        {
            DepthComponentSelection best = new DepthComponentSelection
            {
                Found = false,
                Score = double.MinValue,
                SeedX = centerX,
                SeedY = centerY
            };

            bool[,] visited = new bool[size, size];
            bool[,] candidate = new bool[size, size];
            int[] queue = Pool(ref _queueBuf, size * size);

            for (int sy = 0; sy < size; sy++)
            {
                for (int sx = 0; sx < size; sx++)
                {
                    if (!mask[sy, sx] || visited[sy, sx])
                        continue;

                    Array.Clear(candidate, 0, candidate.Length);
                    int head = 0, tail = 0;
                    queue[tail++] = sy * size + sx;
                    visited[sy, sx] = true;
                    candidate[sy, sx] = true;

                    int pixels = 0;
                    int skinPixels = 0;
                    double sumX = 0.0, sumY = 0.0;
                    int minX = size, minY = size, maxX = -1, maxY = -1;

                    while (head < tail)
                    {
                        int p = queue[head++];
                        int y = p / size;
                        int x = p - y * size;
                        pixels++;
                        sumX += x;
                        sumY += y;
                        if (x < minX) minX = x;
                        if (x > maxX) maxX = x;
                        if (y < minY) minY = y;
                        if (y > maxY) maxY = y;

                        if (IsDepthPixelSkin(x, y, centerX, centerY, roiR,
                            colorPixels, colorWidth, colorHeight, skin, skinGating))
                            skinPixels++;

                        int dp = temporal.GetMm(centerX - roiR + x, centerY - roiR + y);
                        for (int oy = -1; oy <= 1; oy++)
                        {
                            for (int ox = -1; ox <= 1; ox++)
                            {
                                if (ox == 0 && oy == 0)
                                    continue;
                                int nx = x + ox, ny = y + oy;
                                if (nx < 0 || ny < 0 || nx >= size || ny >= size)
                                    continue;
                                if (!mask[ny, nx] || visited[ny, nx])
                                    continue;

                                int gx = centerX - roiR + nx;
                                int gy = centerY - roiR + ny;
                                int dq = temporal.GetMm(gx, gy);
                                if (dq > 0 && dp > 0 && Math.Abs(dq - dp) > continuityMm)
                                    continue;

                                visited[ny, nx] = true;
                                candidate[ny, nx] = true;
                                queue[tail++] = ny * size + nx;
                            }
                        }
                    }

                    if (pixels < 20)
                        continue;

                    double areaMm2 = pixels / Math.Max(0.0001, pxPerMm * pxPerMm);
                    if (areaMm2 < 1800.0 || areaMm2 > 48000.0)
                        continue;

                    double palmCx, palmCy;
                    double palmR = FindPalm(candidate, size, out palmCx, out palmCy);
                    if (palmR < 2.5)
                        continue;

                    double centroidX = sumX / pixels;
                    double centroidY = sumY / pixels;
                    double centerDist = Math.Sqrt(
                        (centroidX - roiR) * (centroidX - roiR) +
                        (centroidY - roiR) * (centroidY - roiR));
                    // A mão deve continuar próxima do joint do esqueleto. Componentes
                    // periféricos (prateleira/rosto/torso) deixam de ser candidatos válidos.
                    if (centerDist > roiR * 0.72)
                        continue;
                    double centerScore = Math.Exp(-0.5 * Math.Pow(centerDist / Math.Max(5.0, roiR * 0.42), 2.0));

                    double areaRatio = areaMm2 / TypicalHandAreaMm2;
                    double areaScore = Trap(areaRatio, 0.16, 0.45, 2.8, 4.3);

                    double palmScore = Trap(palmR / Math.Max(1.0, expectedPalmRadiusPx), 0.42, 0.72, 1.9, 2.7);
                    double skinRatio = pixels > 0 ? skinPixels / (double)pixels : 0.0;
                    double skinScore = skinGating
                        ? Math.Min(1.0, skinRatio / 0.34)
                        : 0.50;

                    double forward = (centroidX - roiR) * dirX + (centroidY - roiR) * dirY;
                    double forwardScore = Math.Max(0.0, Math.Min(1.0, 0.50 + forward / Math.Max(1.0, roiR)));

                    double bboxArea = Math.Max(1.0, (maxX - minX + 1) * (maxY - minY + 1));
                    double fill = pixels / bboxArea;
                    double compactScore = Trap(fill, 0.08, 0.18, 0.82, 0.98);

                    // Cor recebe peso alto quando disponível, mas nunca é obrigatório:
                    // pele escura/contraluz/automação da câmera não deve apagar a mão.
                    double score =
                        0.24 * centerScore +
                        0.24 * palmScore +
                        0.18 * areaScore +
                        0.20 * skinScore +
                        0.09 * forwardScore +
                        0.05 * compactScore;

                    // Se a hipótese é enorme ou muito distante do joint, derruba o score.
                    if (areaMm2 > 30000.0) score *= 0.72;
                    if (centerDist > roiR * 0.90) score *= 0.55;

                    if (!best.Found || score > best.Score)
                    {
                        best.Found = true;
                        best.Score = score;
                        best.SeedX = (int)Math.Round(palmCx);
                        best.SeedY = (int)Math.Round(palmCy);
                        if (best.SeedX < 0 || best.SeedY < 0 || best.SeedX >= size || best.SeedY >= size || !mask[best.SeedY, best.SeedX])
                        {
                            best.SeedX = sx;
                            best.SeedY = sy;
                        }
                        best.Pixels = pixels;
                        best.SkinPixels = skinPixels;
                    }
                }
            }

            return best;
        }

        private static bool IsDepthPixelSkin(
            int localX,
            int localY,
            int centerX,
            int centerY,
            int roiR,
            byte[] colorPixels,
            int colorWidth,
            int colorHeight,
            SkinModel skin,
            bool skinGating)
        {
            if (!skinGating || !_depthToColorValid || colorPixels == null)
                return false;

            int gx = centerX - roiR + localX;
            int gy = centerY - roiR + localY;
            if (gx < 0 || gy < 0 || gx >= 320 || gy >= 240)
                return false;

            ColorImagePoint cp = _depthToColor[gy * 320 + gx];
            if (cp.X < 0 || cp.Y < 0 || cp.X >= colorWidth || cp.Y >= colorHeight)
                return false;

            int off = (cp.Y * colorWidth + cp.X) * 4;
            if (off < 0 || off + 2 >= colorPixels.Length)
                return false;

            byte b = colorPixels[off];
            byte g = colorPixels[off + 1];
            byte r = colorPixels[off + 2];
            return IsLikelySkin(r, g, b) || MatchesAdaptiveSkin(r, g, b, skin);
        }

        /// <summary>
        /// Procura uma superfície estável dentro de uma janela local em torno do joint e
        /// dentro de uma banda de profundidade próxima ao Z do skeleton. Retorna 0 se inválida.
        /// </summary>
        private static int NearestSurfaceDepth(
            DepthTemporalBuffer t, int cx, int cy, int roiR, int jointMm, out double unknownRatio)
        {
            Array.Clear(_hist, 0, _hist.Length);
            int total = 0, unknown = 0;
            int lo = jointMm - 150, hi = jointMm + 130;
            int sampleRadius = Math.Max(7, (int)Math.Round(roiR * 0.58));
            int r2 = sampleRadius * sampleRadius;

            for (int dy = -roiR; dy <= roiR; dy++)
            {
                int y = cy + dy;
                if (y < 0 || y >= t.Height) continue;
                for (int dx = -roiR; dx <= roiR; dx++)
                {
                    int x = cx + dx;
                    if (x < 0 || x >= t.Width) continue;
                    if (dx * dx + dy * dy > r2) continue;

                    total++;
                    int d = t.GetMm(x, y);
                    if (d <= 0) { unknown++; continue; }
                    if (d >= lo && d <= hi)
                        _hist[(d - DepthTemporalBuffer.MinMm) / 10]++;
                }
            }

            unknownRatio = total > 0 ? unknown / (double)total : 1.0;
            if (total == 0)
                return 0;

            int minCount = Math.Max(12, (int)(total * 0.025));
            int bestBin = -1;
            for (int b = 0; b <= _hist.Length - 6; b++)
            {
                int sum = 0;
                for (int k = 0; k < 6; k++) sum += _hist[b + k];
                if (sum >= minCount) { bestBin = b; break; }
            }
            if (bestBin < 0)
                return 0;

            int clusterSum = 0;
            for (int k = 0; k < 6; k++) clusterSum += _hist[bestBin + k];
            int half = clusterSum / 2, acc = 0, medBin = bestBin;
            for (int k = 0; k < 6; k++)
            {
                acc += _hist[bestBin + k];
                if (acc >= half) { medBin = bestBin + k; break; }
            }
            return DepthTemporalBuffer.MinMm + medBin * 10 + 5;
        }

        /// <summary>
        /// Centro da palma = centroide dos pixels com distância-à-borda >= 85% do máximo.
        /// Retorna o raio do círculo inscrito (px).
        /// </summary>
        private static double FindPalm(bool[,] component, int size, out double cx, out double cy)
        {
            const int Inf = 1 << 20;
            int cells = size * size;
            int[] dt = Pool(ref _dtBuf, cells);

            for (int i = 0; i < cells; i++)
                dt[i] = component[i / size, i % size] ? Inf : 0;

            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    int i = y * size + x;
                    if (!component[y, x]) continue;
                    int v = dt[i];
                    v = Math.Min(v, Dist(dt, x - 1, y, size) + 3);
                    v = Math.Min(v, Dist(dt, x, y - 1, size) + 3);
                    v = Math.Min(v, Dist(dt, x - 1, y - 1, size) + 4);
                    v = Math.Min(v, Dist(dt, x + 1, y - 1, size) + 4);
                    dt[i] = v;
                }
            }
            for (int y = size - 1; y >= 0; y--)
            {
                for (int x = size - 1; x >= 0; x--)
                {
                    int i = y * size + x;
                    if (!component[y, x]) continue;
                    int v = dt[i];
                    v = Math.Min(v, Dist(dt, x + 1, y, size) + 3);
                    v = Math.Min(v, Dist(dt, x, y + 1, size) + 3);
                    v = Math.Min(v, Dist(dt, x + 1, y + 1, size) + 4);
                    v = Math.Min(v, Dist(dt, x - 1, y + 1, size) + 4);
                    dt[i] = v;
                }
            }

            int max = 0;
            for (int i = 0; i < cells; i++)
                if (component[i / size, i % size] && dt[i] > max)
                    max = dt[i];

            int thr = (int)(max * 0.85);
            double sx = 0, sy = 0; int n = 0;
            for (int i = 0; i < cells; i++)
            {
                int y = i / size, x = i - y * size;
                if (component[y, x] && dt[i] >= thr) { sx += x; sy += y; n++; }
            }

            if (n == 0) { cx = size / 2.0; cy = size / 2.0; return 1.0; }
            cx = sx / n;
            cy = sy / n;
            return Math.Max(1.0, max / 3.0);
        }

        private static double Trap(double v, double a, double b, double c, double d)
        {
            if (v <= a || v >= d) return 0.0;
            if (v < b) return (v - a) / (b - a);
            if (v <= c) return 1.0;
            return (d - v) / (d - c);
        }

        private struct ColorComponentSelection
        {
            public bool Found;
            public int SeedX;
            public int SeedY;
            public double Score;
        }

        private static ColorComponentSelection FindBestColorComponent(
            bool[,] mask,
            int size,
            int center,
            double dirX,
            double dirY,
            double zMm,
            int colorWidth,
            int colorHeight)
        {
            ColorComponentSelection best = new ColorComponentSelection
            {
                Found = false,
                SeedX = center,
                SeedY = center,
                Score = double.MinValue
            };

            bool[,] visited = new bool[size, size];
            bool[,] candidate = new bool[size, size];
            int[] queue = Pool(ref _queueBuf, size * size);
            double pxPerMm = ColorFocalPx / Math.Max(1.0, zMm);
            double expectedPalmPx = ExpectedPalmRadiusMm * pxPerMm;

            for (int sy = 0; sy < size; sy++)
            {
                for (int sx = 0; sx < size; sx++)
                {
                    if (!mask[sy, sx] || visited[sy, sx])
                        continue;

                    Array.Clear(candidate, 0, candidate.Length);
                    int head = 0, tail = 0;
                    queue[tail++] = sy * size + sx;
                    visited[sy, sx] = true;
                    candidate[sy, sx] = true;
                    int pixels = 0;
                    double sumX = 0.0, sumY = 0.0;
                    int minX = size, minY = size, maxX = -1, maxY = -1;

                    while (head < tail)
                    {
                        int p = queue[head++];
                        int y = p / size;
                        int x = p - y * size;
                        pixels++;
                        sumX += x;
                        sumY += y;
                        if (x < minX) minX = x;
                        if (x > maxX) maxX = x;
                        if (y < minY) minY = y;
                        if (y > maxY) maxY = y;

                        for (int oy = -1; oy <= 1; oy++)
                        {
                            for (int ox = -1; ox <= 1; ox++)
                            {
                                if (ox == 0 && oy == 0)
                                    continue;
                                int nx = x + ox, ny = y + oy;
                                if (nx < 0 || ny < 0 || nx >= size || ny >= size)
                                    continue;
                                if (!mask[ny, nx] || visited[ny, nx])
                                    continue;
                                visited[ny, nx] = true;
                                candidate[ny, nx] = true;
                                queue[tail++] = ny * size + nx;
                            }
                        }
                    }

                    if (pixels < 50)
                        continue;

                    double areaMm2 = pixels / Math.Max(0.0001, pxPerMm * pxPerMm);
                    if (areaMm2 < 1400.0 || areaMm2 > 42000.0)
                        continue;

                    double palmCx, palmCy;
                    double palmR = FindPalm(candidate, size, out palmCx, out palmCy);
                    double palmScore = Trap(palmR / Math.Max(1.0, expectedPalmPx), 0.38, 0.70, 1.9, 2.8);

                    double centerX = sumX / pixels;
                    double centerY = sumY / pixels;
                    double centerDist = Math.Sqrt(
                        (centerX - center) * (centerX - center) +
                        (centerY - center) * (centerY - center));
                    // O fallback só deve procurar nas proximidades do último ponto conhecido
                    // do skeleton, nunca aceitar qualquer região cor-de-pele da imagem.
                    if (centerDist > center * 0.58)
                        continue;
                    double centerScore = Math.Exp(-0.5 * Math.Pow(centerDist / Math.Max(6.0, size * 0.16), 2.0));

                    double forward = (centerX - center) * dirX + (centerY - center) * dirY;
                    double forwardScore = Math.Max(0.0, Math.Min(1.0, 0.50 + forward / Math.Max(1.0, center)));

                    double bboxArea = Math.Max(1.0, (maxX - minX + 1) * (maxY - minY + 1));
                    double fill = pixels / bboxArea;
                    double fillScore = Trap(fill, 0.08, 0.16, 0.82, 0.99);

                    double score = 0.32 * palmScore +
                                   0.32 * centerScore +
                                   0.20 * forwardScore +
                                   0.16 * fillScore;

                    if (score > best.Score)
                    {
                        best.Found = true;
                        best.Score = score;
                        best.SeedX = (int)Math.Round(palmCx);
                        best.SeedY = (int)Math.Round(palmCy);
                        if (best.SeedX < 0 || best.SeedY < 0 || best.SeedX >= size || best.SeedY >= size || !mask[best.SeedY, best.SeedX])
                        {
                            best.SeedX = sx;
                            best.SeedY = sy;
                        }
                    }
                }
            }

            return best;
        }

        private static FingerAnalysis AnalyzeColorFallback(
            SkeletonPoint hand,
            SkeletonPoint wrist,
            CoordinateMapper mapper,
            byte[] colorPixels,
            int colorWidth,
            int colorHeight)
        {
            FingerAnalysis empty = new FingerAnalysis { UsedColorFallback = true };
            if (mapper == null || colorPixels == null ||
                colorWidth <= 0 || colorHeight <= 0 ||
                colorPixels.Length < colorWidth * colorHeight * 4)
                return empty;

            ColorImagePoint hp = mapper.MapSkeletonPointToColorPoint(
                hand, ColorImageFormat.RgbResolution640x480Fps30);
            ColorImagePoint wp = mapper.MapSkeletonPointToColorPoint(
                wrist, ColorImageFormat.RgbResolution640x480Fps30);

            if (hp.X < 0 || hp.Y < 0 || hp.X >= colorWidth || hp.Y >= colorHeight)
                return empty;

            double dirX = hp.X - wp.X;
            double dirY = hp.Y - wp.Y;
            double dirLen = Math.Sqrt(dirX * dirX + dirY * dirY);
            if (dirLen < 8.0)
            {
                dirX = 0.0;
                dirY = -1.0;
                dirLen = 1.0;
            }
            else
            {
                dirX /= dirLen;
                dirY /= dirLen;
            }

            // Escala aproximada pela separação pulso->mão.
            // ROI proporcional à distância do skeleton (foco do RGB ~525 px).
            double zMm = Math.Max(700.0, hand.Z * 1000.0);
            int radius = ClampInt((int)Math.Round(RoiHalfMm * ColorFocalPx / zMm), 42, 105);
            int size = radius * 2 + 1;

            bool[,] mask = new bool[size, size];
            bool[,] component = new bool[size, size];
            SkinModel skinModel = BuildColorSkinModel(colorPixels, colorWidth, colorHeight, hp);
            bool adaptiveSkin = skinModel.Enabled;

            int skinPixels = 0;
            for (int y = -radius; y <= radius; y++)
            {
                int gy = hp.Y + y;
                if (gy < 0 || gy >= colorHeight)
                    continue;

                for (int x = -radius; x <= radius; x++)
                {
                    int gx = hp.X + x;
                    if (gx < 0 || gx >= colorWidth)
                        continue;
                    if (x * x + y * y > radius * radius)
                        continue;

                    int off = (gy * colorWidth + gx) * 4;
                    byte b = colorPixels[off];
                    byte g = colorPixels[off + 1];
                    byte r = colorPixels[off + 2];

                    bool skinOk = IsLikelySkin(r, g, b) ||
                        (adaptiveSkin && MatchesAdaptiveSkin(r, g, b, skinModel));
                    if (!skinOk)
                        continue;

                    double forward = x * dirX + y * dirY;
                    if (forward < -0.80 * radius)
                        continue;

                    mask[y + radius, x + radius] = true;
                    skinPixels++;
                }
            }

            FillTinyHoles(mask, size);
            RemoveIsolatedPixels(mask, size);

            ColorComponentSelection colorSelection = FindBestColorComponent(
                mask, size, radius, dirX, dirY, zMm, colorWidth, colorHeight);

            if (!colorSelection.Found || colorSelection.Score < 0.60)
            {
                empty.Reason = "fallback RGB sem candidato forte";
                return empty;
            }

            int seedX = colorSelection.SeedX;
            int seedY = colorSelection.SeedY;

            int[] queue = Pool(ref _queueBuf, size * size);
            int head = 0, tail = 0;
            queue[tail++] = seedY * size + seedX;
            component[seedY, seedX] = true;
            int componentPixels = 0;

            while (head < tail)
            {
                int p = queue[head++];
                int y = p / size;
                int x = p - y * size;
                componentPixels++;

                for (int oy = -1; oy <= 1; oy++)
                {
                    for (int ox = -1; ox <= 1; ox++)
                    {
                        if (ox == 0 && oy == 0)
                            continue;
                        int nx = x + ox, ny = y + oy;
                        if (nx < 0 || ny < 0 || nx >= size || ny >= size)
                            continue;
                        int q = ny * size + nx;
                        if (!mask[ny, nx] || component[ny, nx])
                            continue;
                        component[ny, nx] = true;
                        queue[tail++] = q;
                    }
                }
            }

            if (componentPixels < 60)
                return empty;

            double sumX = 0.0, sumY = 0.0;
            int n = 0;
            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    if (!component[y, x])
                        continue;
                    double dx = x - radius, dy = y - radius;
                    double forward = dx * dirX + dy * dirY;
                    if (forward < 12.0)
                    {
                        sumX += x;
                        sumY += y;
                        n++;
                    }
                }
            }

            // Centro da palma pela transformada de distância (em vez de média com o joint).
            double centerX, centerY;
            double palmR = FindPalm(component, size, out centerX, out centerY);
            double expectedColorPx = ExpectedPalmRadiusMm * ColorFocalPx / zMm;
            if (palmR < 0.45 * expectedColorPx || palmR > 2.5 * expectedColorPx)
                return empty;    // não tem tamanho de mão nesta distância (rosto/braço/camiseta)

            // Silhueta que ocupa quase todo o círculo = rosto/braço/tecido, não uma mão.
            if (componentPixels > 0.62 * Math.PI * radius * radius)
                return empty;

            int palmRadius = Math.Max(5, (int)Math.Round(palmR));
            double plaus = Trap(palmR / expectedColorPx, 0.45, 0.75, 1.7, 2.5);

            double confidence;
            int count;
            int peaks;
            int tipX;
            int tipY;

            AnalyzeRadialGeneric(
                component, centerX, centerY, palmRadius,
                dirX, dirY, size,
                out count, out peaks, out confidence, out tipX, out tipY);

            confidence = Math.Min(colorSelection.Score, plaus * Math.Min(1.0, skinPixels / 220.0));
            confidence = Math.Max(0.0, Math.Min(0.88, confidence));

            return new FingerAnalysis
            {
                HandFound = confidence >= 0.60 && colorSelection.Score >= 0.60,
                Count = Math.Min(5, Math.Max(0, count)),
                Peaks = peaks,
                Confidence = confidence,
                ValidPixels = componentPixels,
                HandDepthMm = 0,
                RoiRadius = 52,
                SkinPixels = skinPixels,
                SkinGating = true,
                UsedColorFallback = true,
                PalmRadiusPx = palmRadius,
                PalmX = hp.X + (int)Math.Round(centerX) - radius,
                PalmY = hp.Y + (int)Math.Round(centerY) - radius,
                TipX = hp.X + tipX - radius,
                TipY = hp.Y + tipY - radius,
                DebugMask = BuildColorDebugMask(component, size, DebugSize),
                Reason = confidence >= 0.60 ? "fallback RGB" : "fallback RGB fraco"
            };
        }

        private static void AnalyzeRadial(
            bool[,] component, double cx, double cy, int palmRadius,
            double dirX, double dirY, int size,
            out int count, out int peaks, out double confidence,
            out int tipX, out int tipY)
        {
            AnalyzeRadialGeneric(component, cx, cy, palmRadius, dirX, dirY, size,
                out count, out peaks, out confidence, out tipX, out tipY);
        }

        private static void AnalyzeRadialGeneric(
            bool[,] component, double cx, double cy, int palmRadius,
            double dirX, double dirY, int size,
            out int count, out int peaks, out double confidence,
            out int tipX, out int tipY)
        {
            double[] radial = new double[Samples];
            int maxR = (int)Math.Round(4.0 * palmRadius);
            maxR = Math.Min(maxR, Math.Max(12, size / 2 - 2));

            for (int i = 0; i < Samples; i++)
            {
                double a = 2.0 * Math.PI * i / Samples;
                double ux = Math.Cos(a), uy = Math.Sin(a);
                double farthest = 0.0;
                int miss = 0;

                // Caminha a partir da palma enquanto estiver dentro da mão (tolera 2 falhas de
                // ruído). O v9 pegava o pixel MAIS LONGE no raio, podendo pular vãos entre dedos.
                for (double r = 1.0; r <= maxR; r += 0.75)
                {
                    int x = (int)Math.Round(cx + ux * r);
                    int y = (int)Math.Round(cy + uy * r);
                    if (x < 0 || y < 0 || x >= size || y >= size)
                        break;
                    if (component[y, x]) { farthest = r; miss = 0; }
                    else if (++miss > 2) break;
                }

                double forward = ux * dirX + uy * dirY;
                if (forward < -0.48)
                    farthest = Math.Min(farthest, Math.Max(2.0, palmRadius - 1.0));

                radial[i] = farthest;
            }

            SmoothCircular(radial);

            double threshold = Math.Max(palmRadius + 3.0, palmRadius * PeakThresholdK);
            double prominence = Math.Max(1.8, palmRadius * PeakProminenceK);
            int minSeparation = 4;

            peaks = CountPeaks(radial, threshold, prominence, minSeparation);
            count = peaks > 5 ? 5 : peaks;

            tipX = 0;
            tipY = 0;
            if (peaks > 0)
            {
                int idx = StrongestPeakIndex(radial, threshold);
                double a = 2.0 * Math.PI * idx / Samples;
                tipX = (int)Math.Round(cx + Math.Cos(a) * radial[idx]);
                tipY = (int)Math.Round(cy + Math.Sin(a) * radial[idx]);
            }

            // A confiança de "isto é uma mão" é calculada por quem chama (área/raio plausíveis).
            confidence = 0.0;
        }

        private static SkinModel BuildColorSkinModel(
            byte[] colorPixels,
            int colorWidth,
            int colorHeight,
            ColorImagePoint center)
        {
            SkinModel model = new SkinModel();
            if (colorPixels == null ||
                colorWidth <= 0 || colorHeight <= 0 ||
                colorPixels.Length < colorWidth * colorHeight * 4)
                return model;

            double sumRn = 0.0, sumGn = 0.0, sumBri = 0.0;
            int n = 0;

            for (int y = -12; y <= 12; y++)
            {
                int yy = center.Y + y;
                if (yy < 0 || yy >= colorHeight)
                    continue;

                for (int x = -12; x <= 12; x++)
                {
                    int xx = center.X + x;
                    if (xx < 0 || xx >= colorWidth)
                        continue;

                    int off = (yy * colorWidth + xx) * 4;
                    byte b = colorPixels[off];
                    byte g = colorPixels[off + 1];
                    byte r = colorPixels[off + 2];

                    if (!IsLikelySkin(r, g, b))
                        continue;

                    double sum = r + g + b;
                    if (sum < 1.0)
                        continue;

                    sumRn += r / sum;
                    sumGn += g / sum;
                    sumBri += sum / (255.0 * 3.0);
                    n++;
                }
            }

            if (n < 8)
                return model;

            model.Enabled = true;
            model.MeanRn = sumRn / n;
            model.MeanGn = sumGn / n;
            model.MeanBrightness = sumBri / n;
            return model;
        }

        private static SkinModel BuildSkinModel(
            byte[] colorPixels,
            int colorWidth,
            int colorHeight,
            CoordinateMapper mapper,
            DepthImagePoint handDepthPoint)
        {
            SkinModel model = new SkinModel();
            if (colorPixels == null ||
                colorWidth <= 0 || colorHeight <= 0 ||
                colorPixels.Length < colorWidth * colorHeight * 4)
                return model;

            ColorImagePoint cp = mapper.MapDepthPointToColorPoint(
                DepthImageFormat.Resolution320x240Fps30,
                handDepthPoint,
                ColorImageFormat.RgbResolution640x480Fps30);

            if (cp.X < 0 || cp.Y < 0 || cp.X >= colorWidth || cp.Y >= colorHeight)
                return model;

            double sumRn = 0, sumGn = 0, sumBri = 0;
            int n = 0;
            for (int y = -9; y <= 9; y++)
            {
                int yy = cp.Y + y;
                if (yy < 0 || yy >= colorHeight)
                    continue;

                for (int x = -9; x <= 9; x++)
                {
                    int xx = cp.X + x;
                    if (xx < 0 || xx >= colorWidth)
                        continue;

                    int off = (yy * colorWidth + xx) * 4;
                    byte b = colorPixels[off];
                    byte g = colorPixels[off + 1];
                    byte r = colorPixels[off + 2];

                    if (!IsLikelySkin(r, g, b))
                        continue;

                    double s = r + g + b;
                    if (s < 1.0)
                        continue;

                    sumRn += r / s;
                    sumGn += g / s;
                    sumBri += s / (255.0 * 3.0);
                    n++;
                }
            }

            if (n < 6)
                return model;

            model.Enabled = true;
            model.MeanRn = sumRn / n;
            model.MeanGn = sumGn / n;
            model.MeanBrightness = sumBri / n;
            return model;
        }

        private static bool IsLikelySkin(byte r, byte g, byte b)
        {
            double y = 0.299 * r + 0.587 * g + 0.114 * b;
            double cr = 128.0 + 0.713 * (r - y);
            double cb = 128.0 + 0.564 * (b - y);
            if (y < 25.0)
                return false;

            return cr >= 118.0 && cr <= 198.0 &&
                   cb >= 65.0 && cb <= 158.0 &&
                   r >= b * 1.03 &&
                   r >= g * 0.92;
        }

        private static bool MatchesAdaptiveSkin(byte r, byte g, byte b, SkinModel model)
        {
            if (!model.Enabled)
                return false;

            double s = r + g + b;
            if (s < 1.0)
                return false;

            double rn = r / s;
            double gn = g / s;
            double bri = s / (255.0 * 3.0);

            double chroma = Math.Sqrt(
                (rn - model.MeanRn) * (rn - model.MeanRn) +
                (gn - model.MeanGn) * (gn - model.MeanGn));

            double light = Math.Abs(bri - model.MeanBrightness);

            return chroma <= 0.095 &&
                   light <= 0.30 &&
                   r >= b * 1.02;
        }

        private static void FillTinyHoles(bool[,] mask, int size)
        {
            for (int y = 1; y < size - 1; y++)
            {
                for (int x = 1; x < size - 1; x++)
                {
                    if (mask[y, x])
                        continue;

                    int n = 0;
                    for (int oy = -1; oy <= 1; oy++)
                        for (int ox = -1; ox <= 1; ox++)
                            if (mask[y + oy, x + ox])
                                n++;

                    if (n >= 7)
                        mask[y, x] = true;
                }
            }
        }

        private static void RemoveIsolatedPixels(bool[,] mask, int size)
        {
            for (int y = 1; y < size - 1; y++)
            {
                for (int x = 1; x < size - 1; x++)
                {
                    if (!mask[y, x])
                        continue;

                    int n = 0;
                    for (int oy = -1; oy <= 1; oy++)
                        for (int ox = -1; ox <= 1; ox++)
                            if (!(ox == 0 && oy == 0) && mask[y + oy, x + ox])
                                n++;

                    if (n <= 1)
                        mask[y, x] = false;
                }
            }
        }

        private static int Dist(int[] dt, int x, int y, int size)
        {
            if (x < 0 || y < 0 || x >= size || y >= size)
                return 0;
            return dt[y * size + x];
        }

        private static int MedianAround(DepthTemporalBuffer temporal, int cx, int cy, int radius)
        {
            int[] values = new int[49];
            int n = 0;

            for (int y = -radius; y <= radius; y++)
            {
                for (int x = -radius; x <= radius; x++)
                {
                    int d = temporal.GetMm(cx + x, cy + y);
                    if (d > 0)
                        values[n++] = d;
                }
            }

            if (n == 0)
                return 0;

            Array.Sort(values, 0, n);
            return values[n / 2];
        }

        private static double[] _smoothBuffer = new double[Samples];
        private static void SmoothCircular(double[] values)
        {
            for (int i = 0; i < values.Length; i++)
            {
                double sum = 0.0;
                double weight = 0.0;
                for (int k = -2; k <= 2; k++)
                {
                    double w = 3.0 - Math.Abs(k);
                    int idx = (i + k + values.Length) % values.Length;
                    sum += values[idx] * w;
                    weight += w;
                }
                _smoothBuffer[i] = sum / weight;
            }

            for (int i = 0; i < values.Length; i++)
                values[i] = _smoothBuffer[i];
        }

        private static int CountPeaks(
            double[] values, double threshold, double prominence, int minSeparation)
        {
            int[] candidates = new int[values.Length];
            double[] heights = new double[values.Length];
            int n = 0;

            for (int i = 0; i < values.Length; i++)
            {
                int prev = (i - 1 + values.Length) % values.Length;
                int next = (i + 1) % values.Length;
                if (values[i] < threshold ||
                    values[i] < values[prev] ||
                    values[i] < values[next])
                    continue;

                double localMin = values[i];
                for (int k = -5; k <= 5; k++)
                    localMin = Math.Min(
                        localMin, values[(i + k + values.Length) % values.Length]);

                double prom = values[i] - localMin;
                if (prom < prominence)
                    continue;

                candidates[n] = i;
                heights[n] = prom + values[i] * 0.08;
                n++;
            }

            for (int i = 0; i < n - 1; i++)
            {
                for (int j = i + 1; j < n; j++)
                {
                    if (heights[j] > heights[i])
                    {
                        double h = heights[i]; heights[i] = heights[j]; heights[j] = h;
                        int c = candidates[i]; candidates[i] = candidates[j]; candidates[j] = c;
                    }
                }
            }

            bool[] selected = new bool[values.Length];
            int kept = 0;
            for (int i = 0; i < n && kept < 5; i++)
            {
                int idx = candidates[i];
                bool tooClose = false;
                for (int j = 0; j < values.Length; j++)
                {
                    if (!selected[j])
                        continue;

                    int d = Math.Abs(idx - j);
                    d = Math.Min(d, values.Length - d);
                    if (d < minSeparation)
                    {
                        tooClose = true;
                        break;
                    }
                }

                if (tooClose)
                    continue;

                selected[idx] = true;
                kept++;
            }

            return kept;
        }

        private static int StrongestPeakIndex(double[] values, double threshold)
        {
            int best = 0;
            double bestValue = threshold;
            for (int i = 0; i < values.Length; i++)
            {
                if (values[i] > bestValue)
                {
                    bestValue = values[i];
                    best = i;
                }
            }
            return best;
        }

        private static byte[] BuildDebugMask(
            bool[,] rawMask, bool[,] component, int size)
        {
            byte[] debug = new byte[DebugSize * DebugSize];
            for (int y = 0; y < DebugSize; y++)
            {
                int iy = (int)Math.Round((double)y * (size - 1) / Math.Max(1, DebugSize - 1));
                for (int x = 0; x < DebugSize; x++)
                {
                    int ix = (int)Math.Round((double)x * (size - 1) / Math.Max(1, DebugSize - 1));
                    if (component != null && component[iy, ix])
                        debug[y * DebugSize + x] = 255;
                    else if (rawMask != null && rawMask[iy, ix])
                        debug[y * DebugSize + x] = 110;
                }
            }
            return debug;
        }

        private static byte[] BuildColorDebugMask(bool[,] component, int size, int outSize)
        {
            byte[] debug = new byte[outSize * outSize];
            if (component == null || size <= 0)
                return debug;

            for (int y = 0; y < outSize; y++)
            {
                double sy = (double)y * (size - 1) / Math.Max(1, outSize - 1);
                int iy = (int)Math.Round(sy);
                for (int x = 0; x < outSize; x++)
                {
                    double sx = (double)x * (size - 1) / Math.Max(1, outSize - 1);
                    int ix = (int)Math.Round(sx);
                    debug[y * outSize + x] = component[iy, ix] ? (byte)255 : (byte)0;
                }
            }

            return debug;
        }

        private static int ClampInt(int value, int min, int max)
        {
            return value < min ? min : value > max ? max : value;
        }
    }
}
