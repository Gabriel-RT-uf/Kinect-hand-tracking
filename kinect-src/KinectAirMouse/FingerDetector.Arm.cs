using System;
using Microsoft.Kinect;

namespace KinectAirMouse
{
    /// <summary>
    /// Referência do corpo vinda do skeleton. Só usamos o OMBRO (o joint mais estável do
    /// Kinect v1); a mão é achada no depth, não pelo joint de mão.
    /// </summary>
    public struct ArmContext
    {
        public int ShoulderU, ShoulderV;     // centro dos ombros no depth (px)
        public int BodyZMm;                  // plano do tronco (mm)
        public double RightImageSign;        // +1 se a direita do usuário = +x no depth
        public int TargetSide;               // +1 direita, -1 esquerda, 0 qualquer
        public bool HasPrev;                 // há uma ponta anterior (continuidade)
        public double PrevX, PrevY, PrevZ;   // ponta anterior (mm, referencial do depth)
    }

    /// <summary>
    /// Localização da mão sem depender do joint de mão do skeleton.
    ///
    /// Por que: o joint de mão do Kinect v1 troca de lado, cai no cotovelo e some quando o
    /// usuário se aproxima. Já o depth entrega, por pixel, o PlayerIndex ("isto é uma pessoa").
    ///
    /// 1. Candidatos = pixels de PESSOA que estão pelo menos 9 cm à frente do plano do tronco.
    ///    Estante, parede e objetos não são pessoa, então nunca entram.
    /// 2. Componentes conectados por continuidade de superfície (braço = 1 componente).
    /// 3. A ponta do braço = pontos do componente MAIS DISTANTES do ombro (em 3D). Isso é a
    ///    mão, e não o cotovelo, mesmo que o skeleton ache o contrário.
    /// 4. A mão = pixels a até 20 cm da ponta; o resto é antebraço.
    /// 5. Lado (direita/esquerda) vem da posição da ponta em relação ao centro dos ombros.
    /// 6. Se a ponta visível termina numa região sem depth (mão a &lt;0,8 m, zona cega do
    ///    Kinect 360), a posição é extrapolada pelo antebraço em vez de perder a mão.
    /// </summary>
    public static partial class FingerDetector
    {
        private const int ArmFrontMm = 90;
        private const int ForwardMinMm = 150;
        private const double HandReachMm = 200.0;
        private const int MinArmComponentPixels = 40;
        private const double MaxCrossBodyMm = 120.0;
        private const int MaxArmComponents = 16;

        private static readonly object _armWorkspaceGate = new object();
        private static int[] _armQueue = new int[1];
        private static int[] _armStamp = new int[1];
        private static float[] _armDist = new float[1];
        private static int _armStampId;
        private static readonly int[] _armHist = new int[140];
        private static readonly int[] _compStart = new int[MaxArmComponents];
        private static readonly int[] _compLen = new int[MaxArmComponents];

        public static FingerAnalysis AnalyzeArm(ArmContext ctx, DepthTemporalBuffer t)
        {
            // Scratch arrays are static for reuse. Serialize the complete operation so a second
            // caller cannot resize/overwrite the shared queue, stamps, histograms or component spans.
            lock (_armWorkspaceGate)
                return AnalyzeArmCore(ctx, t);
        }

        private static FingerAnalysis AnalyzeArmCore(ArmContext ctx, DepthTemporalBuffer t)
        {
            FingerAnalysis res = new FingerAnalysis();
            if (t == null || t.FrameCount == 0)
            {
                res.Reason = "sem depth";
                return res;
            }

            int W = t.Width, H = t.Height, n = W * H;
            double f = DepthFocalPx * W / 320.0;
            double cu = W / 2.0, cv = H / 2.0;
            int[] mm = t.Mm;
            byte[] pl = t.Player;

            if (_armQueue.Length < n)
            {
                _armQueue = new int[n];
                _armStamp = new int[n];
                _armDist = new float[n];
                _armStampId = 0;
            }
            _armStampId++;

            int bodyZ = Math.Max(600, ctx.BodyZMm);
            int front = bodyZ - ArmFrontMm;
            double sx = (ctx.ShoulderU - cu) * bodyZ / f;
            double sy = (ctx.ShoulderV - cv) * bodyZ / f;
            double sz = bodyZ;

            // 1-2) Componentes de PESSOA à frente do tronco.
            int comps = 0, qtail = 0, playerPixels = 0;
            for (int i = 0; i < n; i++)
            {
                int d = mm[i];
                if (d <= 0 || pl[i] == 0)
                    continue;
                playerPixels++;
                if (d > front || _armStamp[i] == _armStampId)
                    continue;
                if (comps >= MaxArmComponents)
                    break;

                int start = qtail, head = qtail;
                _armQueue[qtail++] = i;
                _armStamp[i] = _armStampId;

                while (head < qtail)
                {
                    int p = _armQueue[head++];
                    int py = p / W;
                    int px = p - py * W;
                    int dp = mm[p];
                    int cont = 18 + dp / 100;

                    for (int oy = -1; oy <= 1; oy++)
                    {
                        int ny = py + oy;
                        if (ny < 0 || ny >= H) continue;
                        for (int ox = -1; ox <= 1; ox++)
                        {
                            if (ox == 0 && oy == 0) continue;
                            int nx = px + ox;
                            if (nx < 0 || nx >= W) continue;
                            int q = ny * W + nx;
                            if (_armStamp[q] == _armStampId) continue;
                            int dq = mm[q];
                            if (dq <= 0 || dq > front || pl[q] == 0) continue;
                            if (Math.Abs(dq - dp) > cont) continue;
                            _armStamp[q] = _armStampId;
                            _armQueue[qtail++] = q;
                        }
                    }
                }

                int len = qtail - start;
                if (len >= MinArmComponentPixels)
                {
                    _compStart[comps] = start;
                    _compLen[comps] = len;
                    comps++;
                }
                else
                {
                    qtail = start;   // ruído: descarta e reaproveita o espaço
                }
            }

            if (comps == 0)
            {
                res.Reason = playerPixels == 0
                    ? "o Kinect não segmentou você no depth (sem PlayerIndex)"
                    : "nenhum braço à frente do tronco: estenda a mão (≥ 15 cm)";
                return res;
            }

            // 3) Para cada componente, a ponta = pontos mais distantes do ombro.
            int bestC = -1;
            double bestScore = double.MinValue;
            double bTx = 0, bTy = 0, bTz = 0, bTu = 0, bTv = 0, bLat = 0;
            string rejectReason = null;

            for (int c = 0; c < comps; c++)
            {
                int s = _compStart[c], len = _compLen[c];
                Array.Clear(_armHist, 0, _armHist.Length);

                for (int k = 0; k < len; k++)
                {
                    int p = _armQueue[s + k];
                    int py = p / W;
                    int px = p - py * W;
                    double z = mm[p];
                    double x = (px - cu) * z / f;
                    double y = (py - cv) * z / f;
                    double dx = x - sx, dy = y - sy, dz = z - sz;
                    float dist = (float)Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    _armDist[p] = dist;
                    int bin = (int)(dist / 10.0);
                    if (bin >= _armHist.Length) bin = _armHist.Length - 1;
                    _armHist[bin]++;
                }

                // Aglomerado mais distante com >= 6 pixels (ignora pixels soltos).
                int cum = 0, cutBin = 0;
                for (int b = _armHist.Length - 1; b >= 0; b--)
                {
                    cum += _armHist[b];
                    if (cum >= 6) { cutBin = b; break; }
                }
                double cut = cutBin * 10.0;

                double tx = 0, ty = 0, tz = 0, tu = 0, tv = 0;
                int tn = 0;
                for (int k = 0; k < len; k++)
                {
                    int p = _armQueue[s + k];
                    if (_armDist[p] < cut) continue;
                    int py = p / W;
                    int px = p - py * W;
                    double z = mm[p];
                    tx += (px - cu) * z / f;
                    ty += (py - cv) * z / f;
                    tz += z;
                    tu += px;
                    tv += py;
                    tn++;
                }
                if (tn == 0) continue;
                tx /= tn; ty /= tn; tz /= tn; tu /= tn; tv /= tn;

                double forward = bodyZ - tz;
                if (forward < ForwardMinMm)
                {
                    rejectReason = "braço visível, mas a mão não está ≥ 15 cm à frente do tronco";
                    continue;
                }
                if (cut < 200.0 || cut > 1000.0)
                {
                    rejectReason = "região fora do alcance de um braço";
                    continue;
                }

                double lateral = (tx - sx) * ctx.RightImageSign;   // + = lado direito do usuário
                if (ctx.TargetSide != 0 && lateral * ctx.TargetSide < -MaxCrossBodyMm)
                {
                    rejectReason = "esse braço é do outro lado (mão alvo: " +
                                   (ctx.TargetSide > 0 ? "direita" : "esquerda") + ")";
                    continue;
                }

                double score = cut;
                if (ctx.HasPrev)
                {
                    double ex = tx - ctx.PrevX, ey = ty - ctx.PrevY, ez = tz - ctx.PrevZ;
                    double dprev = Math.Sqrt(ex * ex + ey * ey + ez * ez);
                    if (dprev <= 150.0) score += 300.0;
                    else if (dprev > 300.0) score -= 400.0;
                }

                if (score > bestScore)
                {
                    bestScore = score;
                    bestC = c;
                    bTx = tx; bTy = ty; bTz = tz; bTu = tu; bTv = tv; bLat = lateral;
                }
            }

            if (bestC < 0)
            {
                res.Reason = rejectReason ?? "nenhum braço candidato";
                return res;
            }

            // 4) Mão = até 20 cm da ponta; o resto é antebraço.
            int cs = _compStart[bestC], cl = _compLen[bestC];
            double pxPerMm = f / bTz;
            int minU = int.MaxValue, maxU = -1, minV = int.MaxValue, maxV = -1;
            int handN = 0, foreN = 0;
            double fu = 0, fv = 0, fz = 0;

            for (int k = 0; k < cl; k++)
            {
                int p = _armQueue[cs + k];
                int py = p / W;
                int px = p - py * W;
                double z = mm[p];
                double dx = (px - cu) * z / f - bTx;
                double dy = (py - cv) * z / f - bTy;
                double dz = z - bTz;
                bool isHand = Math.Sqrt(dx * dx + dy * dy + dz * dz) <= HandReachMm;
                _armDist[p] = isHand ? 1f : 0f;   // reaproveita como flag
                if (isHand)
                {
                    handN++;
                    if (px < minU) minU = px;
                    if (px > maxU) maxU = px;
                    if (py < minV) minV = py;
                    if (py > maxV) maxV = py;
                }
                else
                {
                    foreN++;
                    fu += px; fv += py; fz += z;
                }
            }

            res.Side = bLat >= 0 ? 1 : -1;
            res.TipMmX = bTx; res.TipMmY = bTy; res.TipMmZ = bTz;
            res.PalmX = (int)Math.Round(bTu);
            res.PalmY = (int)Math.Round(bTv);
            res.HandDepthMm = (int)Math.Round(bTz);

            if (handN < 12)
            {
                res.Reason = "região da mão pequena demais";
                return res;
            }

            double foreU = 0, foreV = 0;
            if (foreN >= 12)
            {
                foreU = fu / foreN;
                foreV = fv / foreN;
                res.ForearmValid = true;
                res.ForearmX = (int)Math.Round(foreU);
                res.ForearmY = (int)Math.Round(foreV);
                res.ForearmDepthMm = (int)Math.Round(fz / foreN);
            }

            // Recorte quadrado em volta da mão.
            int S = Math.Max(maxU - minU + 1, maxV - minV + 1) + 10;
            S = Math.Max(24, Math.Min(150, S));
            int x0 = (minU + maxU) / 2 - S / 2;
            int y0 = (minV + maxV) / 2 - S / 2;
            res.RoiRadius = S / 2;

            bool[,] component = new bool[S, S];
            bool[,] armMask = new bool[S, S];
            int compPixels = 0;
            for (int k = 0; k < cl; k++)
            {
                int p = _armQueue[cs + k];
                int py = p / W;
                int px = p - py * W;
                int lx = px - x0, ly = py - y0;
                if (lx < 0 || ly < 0 || lx >= S || ly >= S)
                    continue;
                armMask[ly, lx] = true;
                if (_armDist[p] > 0.5f)
                {
                    component[ly, lx] = true;
                    compPixels++;
                }
            }

            // O PlayerIndex do Kinect costuma falhar nos dedos finos: cresce a mão para pixels
            // vizinhos de MESMA superfície (continuidade) e dentro de 20 cm da ponta.
            int[] gq = Pool(ref _queueBuf, S * S);
            int gh = 0, gt = 0;
            for (int ly = 0; ly < S; ly++)
                for (int lx = 0; lx < S; lx++)
                    if (component[ly, lx])
                        gq[gt++] = ly * S + lx;

            double reach = HandReachMm + 15.0;
            while (gh < gt)
            {
                int p = gq[gh++];
                int py = p / S;
                int px = p - py * S;
                int dp = mm[(y0 + py) * W + (x0 + px)];
                int cont = 18 + dp / 100;

                for (int oy = -1; oy <= 1; oy++)
                {
                    int ny = py + oy;
                    int gy = y0 + ny;
                    if (ny < 0 || ny >= S || gy < 0 || gy >= H) continue;
                    for (int ox = -1; ox <= 1; ox++)
                    {
                        if (ox == 0 && oy == 0) continue;
                        int nx = px + ox;
                        int gx = x0 + nx;
                        if (nx < 0 || nx >= S || gx < 0 || gx >= W) continue;
                        if (component[ny, nx]) continue;

                        int dq = mm[gy * W + gx];
                        if (dq <= 0 || dq > front) continue;
                        if (Math.Abs(dq - dp) > cont) continue;

                        double dx = (gx - cu) * dq / f - bTx;
                        double dy = (gy - cv) * dq / f - bTy;
                        double dz = dq - bTz;
                        if (Math.Sqrt(dx * dx + dy * dy + dz * dz) > reach) continue;

                        component[ny, nx] = true;
                        armMask[ny, nx] = true;
                        gq[gt++] = ny * S + nx;
                        compPixels++;
                    }
                }
            }

            res.ValidPixels = compPixels;

            // 6) Mão dentro da zona cega? A ponta visível termina numa área sem depth.
            double dirU, dirV;
            if (res.ForearmValid)
            {
                dirU = bTu - foreU;
                dirV = bTv - foreV;
            }
            else
            {
                dirU = bTu - ctx.ShoulderU;
                dirV = bTv - ctx.ShoulderV;
            }
            double dl = Math.Sqrt(dirU * dirU + dirV * dirV);
            if (dl < 1.0) { dirU = 0.0; dirV = -1.0; }
            else { dirU /= dl; dirV /= dl; }

            int rb = Math.Max(4, (int)Math.Round(70.0 * pxPerMm));
            int bcx = (int)Math.Round(bTu + dirU * rb);
            int bcy = (int)Math.Round(bTv + dirV * rb);
            int unk = 0, tot = 0;
            for (int dy = -rb; dy <= rb; dy++)
            {
                int y = bcy + dy;
                if (y < 0 || y >= H) continue;
                for (int dx = -rb; dx <= rb; dx++)
                {
                    int x = bcx + dx;
                    if (x < 0 || x >= W || dx * dx + dy * dy > rb * rb) continue;
                    tot++;
                    if (mm[y * W + x] <= 0) unk++;
                }
            }

            // Zona cega = a ponta visível termina perto do limite do sensor (< 0,98 m) E logo
            // depois dela não há depth. Só vale como FALLBACK: se a mão inteira foi analisada
            // com boa confiança, isso não é usado (fundo/sombra de IR também geram "sem depth").
            bool blindCandidate = tot >= 12 && unk >= 0.30 * tot && bTz < 980.0;

            // 5) A região precisa PARECER uma mão.
            double areaMm2 = compPixels / (pxPerMm * pxPerMm);
            res.DebugMask = BuildDebugMask(armMask, component, S);
            if (areaMm2 < 2500.0)
            {
                res.Reason = "região pequena demais para ser mão";
                return FinishBlind(res, blindCandidate, armMask, component, S);
            }
            if (areaMm2 > 42000.0)
            {
                res.Reason = "região grande demais para ser só a mão";
                return FinishBlind(res, blindCandidate, armMask, component, S);
            }

            double cx, cy;
            double palmR = FindPalm(component, S, out cx, out cy);
            double expectedPalmPx = ExpectedPalmRadiusMm * pxPerMm;
            if (palmR < 0.45 * expectedPalmPx || palmR > 2.3 * expectedPalmPx)
            {
                res.Reason = "formato não parece uma mão";
                return FinishBlind(res, blindCandidate, armMask, component, S);
            }
            int palmRadius = Math.Max(3, (int)Math.Round(palmR));

            // Direção antebraço -> dedos.
            double dirX, dirY;
            double palmU = x0 + cx, palmV = y0 + cy;
            double vx, vy;
            if (res.ForearmValid)
            {
                vx = palmU - foreU;
                vy = palmV - foreV;
            }
            else
            {
                vx = palmU - ctx.ShoulderU;
                vy = palmV - ctx.ShoulderV;
            }
            double vl = Math.Sqrt(vx * vx + vy * vy);
            if (vl >= 3.0) { dirX = vx / vl; dirY = vy / vl; }
            else { dirX = 0.0; dirY = -1.0; }

            // Corta o antebraço logo atrás da palma.
            for (int y = 0; y < S; y++)
            {
                for (int x = 0; x < S; x++)
                {
                    if (!component[y, x]) continue;
                    double proj = (x - cx) * dirX + (y - cy) * dirY;
                    if (proj < -1.25 * palmR)
                        component[y, x] = false;
                }
            }

            int count, peaks, tipX, tipY;
            double unusedConfidence;
            AnalyzeRadialGeneric(
                component, cx, cy, palmRadius, dirX, dirY, S,
                out count, out peaks, out unusedConfidence, out tipX, out tipY);

            // Profundidade da palma (média perto do centro).
            double ds = 0; int dn = 0;
            int pr = Math.Max(2, (int)Math.Round(palmR * 0.6));
            for (int dy = -pr; dy <= pr; dy++)
            {
                for (int dx = -pr; dx <= pr; dx++)
                {
                    if (dx * dx + dy * dy > pr * pr) continue;
                    int gx = (int)Math.Round(palmU) + dx;
                    int gy = (int)Math.Round(palmV) + dy;
                    if (gx < 0 || gy < 0 || gx >= W || gy >= H) continue;
                    int d = mm[gy * W + gx];
                    if (d > 0) { ds += d; dn++; }
                }
            }
            int palmDepth = dn > 0 ? (int)Math.Round(ds / dn) : (int)Math.Round(bTz);

            double confidence = Trap(areaMm2 / TypicalHandAreaMm2, 0.25, 0.6, 3.2, 3.9)
                              * Trap(palmR / expectedPalmPx, 0.45, 0.75, 1.7, 2.3);

            if (blindCandidate && confidence < 0.55)
                return FinishBlind(res, true, armMask, component, S);

            res.HandFound = confidence >= 0.38;
            res.Count = Math.Min(5, Math.Max(0, count));
            res.Peaks = peaks;
            res.Confidence = confidence;
            res.HandDepthMm = palmDepth;
            res.PalmRadiusPx = palmRadius;
            res.PalmX = (int)Math.Round(palmU);
            res.PalmY = (int)Math.Round(palmV);
            res.TipX = peaks > 0 ? x0 + tipX : 0;
            res.TipY = peaks > 0 ? y0 + tipY : 0;
            res.DebugMask = BuildDebugMask(armMask, component, S);
            res.Reason = res.HandFound ? "ok" : "região pouco plausível como mão";
            return res;
        }

        /// <summary>Converte um resultado fraco em "mão na zona cega" quando há indício de zona cega.</summary>
        private static FingerAnalysis FinishBlind(
            FingerAnalysis res, bool blindCandidate, bool[,] armMask, bool[,] component, int S)
        {
            if (!blindCandidate)
                return res;

            // HandFound means a usable fallback anchor can still be estimated from the forearm;
            // Count=0 means finger posture is unknown in the blind zone. Callers must gate gestures
            // on !BlindZone (the main window does), so this is intentional rather than contradictory.
            res.BlindZone = true;
            res.HandFound = true;
            res.Confidence = 0.45;
            res.Count = 0;
            res.Peaks = 0;
            res.DebugMask = BuildDebugMask(armMask, component, S);
            res.Reason = "mão na zona cega do Kinect (<0,8 m): posição estimada pelo antebraço";
            return res;
        }
    }
}
