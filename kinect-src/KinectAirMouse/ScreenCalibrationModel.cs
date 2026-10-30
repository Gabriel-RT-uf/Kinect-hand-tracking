using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows;

namespace KinectAirMouse
{
    /// <summary>
    /// Projective mapping from Kinect RGB normalized coordinates to normalized Windows screen coordinates.
    /// Four point pairs are sufficient for a homography; nine are captured to reduce pointing noise.
    /// </summary>
    internal sealed class ScreenCalibrationModel
    {
        private const string FileHeader = "ARCO_SCREEN_CALIBRATION_V1";
        private double[] _h;
        public bool IsCalibrated { get { return _h != null && _h.Length == 9; } }
        public double RmsError { get; private set; }
        // Per-target residuals from the homography fit (training points, not independent test errors).
        public double[] PointErrors { get; private set; }

        // Targets shown safely inside the bezel. The mapped cursor is sent almost to the screen edges.
        private static readonly Point[] VisualTargets = new Point[]
        {
            new Point(0.04,0.04), new Point(0.50,0.04), new Point(0.96,0.04),
            new Point(0.04,0.50), new Point(0.50,0.50), new Point(0.96,0.50),
            new Point(0.04,0.96), new Point(0.50,0.96), new Point(0.96,0.96)
        };
        private static readonly Point[] ScreenTargets = new Point[]
        {
            new Point(0.01,0.01), new Point(0.50,0.01), new Point(0.99,0.01),
            new Point(0.01,0.50), new Point(0.50,0.50), new Point(0.99,0.50),
            new Point(0.01,0.99), new Point(0.50,0.99), new Point(0.99,0.99)
        };

        public static int TargetCount { get { return VisualTargets.Length; } }
        public static Point GetVisualTarget(int index) { return VisualTargets[index]; }
        public static Point GetScreenTarget(int index) { return ScreenTargets[index]; }

        public bool TryMap(double x, double y, out Point mapped)
        {
            mapped = new Point(0.5, 0.5);
            if (!IsCalibrated || Double.IsNaN(x) || Double.IsNaN(y) ||
                Double.IsInfinity(x) || Double.IsInfinity(y)) return false;
            double den = _h[6] * x + _h[7] * y + _h[8];
            if (Math.Abs(den) < 1e-8) return false;
            double u = (_h[0] * x + _h[1] * y + _h[2]) / den;
            double v = (_h[3] * x + _h[4] * y + _h[5]) / den;
            if (Double.IsNaN(u) || Double.IsNaN(v) || Double.IsInfinity(u) || Double.IsInfinity(v)) return false;
            mapped = new Point(Clamp(u, 0.005, 0.995), Clamp(v, 0.005, 0.995));
            return true;
        }

        public bool TryFit(IList<Point> source, IList<Point> target, out string error)
        {
            error = "";
            if (source == null || target == null || source.Count != TargetCount || target.Count != TargetCount)
            {
                error = "A calibração precisa de 9 pares de pontos.";
                return false;
            }

            // Solve 8 homography parameters (h22=1) with least squares normal equations.
            double[,] ata = new double[8, 8];
            double[] atb = new double[8];
            for (int i = 0; i < source.Count; i++)
            {
                double x = source[i].X, y = source[i].Y;
                double u = target[i].X, v = target[i].Y;
                if (!Finite(x) || !Finite(y) || !Finite(u) || !Finite(v))
                {
                    error = "Um dos pontos de calibração não é válido.";
                    return false;
                }
                double[] ru = { x, y, 1, 0, 0, 0, -u * x, -u * y };
                double[] rv = { 0, 0, 0, x, y, 1, -v * x, -v * y };
                AccumulateNormal(ata, atb, ru, u);
                AccumulateNormal(ata, atb, rv, v);
            }

            double[] p;
            if (!SolveLinearSystem(ata, atb, out p))
            {
                error = "Os pontos estão degenerados. Refaça a calibração, apontando para todos os alvos.";
                return false;
            }

            double[] h = { p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], 1.0 };
            double sum = 0.0;
            double[] pointErrors = new double[source.Count];
            for (int i = 0; i < source.Count; i++)
            {
                double den = h[6] * source[i].X + h[7] * source[i].Y + 1.0;
                if (Math.Abs(den) < 1e-8)
                {
                    error = "A transformação projetiva não é estável. Refaça a calibração.";
                    return false;
                }
                double u = (h[0] * source[i].X + h[1] * source[i].Y + h[2]) / den;
                double v = (h[3] * source[i].X + h[4] * source[i].Y + h[5]) / den;
                double dx = u - target[i].X, dy = v - target[i].Y;
                pointErrors[i] = Math.Sqrt(dx * dx + dy * dy);
                sum += dx * dx + dy * dy;
            }
            _h = h;
            PointErrors = pointErrors;
            RmsError = Math.Sqrt(sum / source.Count);
            return true;
        }

        public bool Save(string path, out string error)
        {
            error = "";
            if (!IsCalibrated) { error = "Ainda não há calibração válida."; return false; }
            try
            {
                string dir = Path.GetDirectoryName(path);
                if (!String.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                var lines = new List<string> { FileHeader, RmsError.ToString("R", CultureInfo.InvariantCulture),
                    String.Join(";", _h.Select(v => v.ToString("R", CultureInfo.InvariantCulture))) };
                if (PointErrors != null && PointErrors.Length == TargetCount && PointErrors.All(Finite))
                    lines.Add(String.Join(";", PointErrors.Select(v => v.ToString("R", CultureInfo.InvariantCulture))));
                File.WriteAllLines(path, lines);
                return true;
            }
            catch (Exception ex) { error = ex.Message; return false; }
        }

        public bool Load(string path, out string error)
        {
            error = "";
            Clear();
            try
            {
                if (!File.Exists(path)) { error = "Arquivo de calibração ainda não existe."; return false; }
                string[] lines = File.ReadAllLines(path);
                if (lines.Length < 3 || lines[0].Trim() != FileHeader)
                {
                    error = "Formato de calibração desconhecido.";
                    return false;
                }
                double rms = Double.Parse(lines[1], CultureInfo.InvariantCulture);
                string[] fields = lines[2].Split(';');
                if (fields.Length != 9) { error = "Matriz de calibração incompleta."; return false; }
                double[] h = fields.Select(s => Double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
                if (h.Any(v => !Finite(v)) || Math.Abs(h[8]) < 1e-8 || !Finite(rms))
                {
                    error = "Valores de calibração inválidos.";
                    return false;
                }
                _h = h;
                RmsError = rms;
                PointErrors = null;
                // Optional fourth line introduced in v17. Older three-line calibration files remain valid.
                if (lines.Length >= 4)
                {
                    try
                    {
                        string[] errorFields = lines[3].Split(';');
                        if (errorFields.Length == TargetCount)
                        {
                            double[] loadedErrors = errorFields.Select(v => Double.Parse(v, CultureInfo.InvariantCulture)).ToArray();
                            if (loadedErrors.All(v => Finite(v) && v >= 0.0)) PointErrors = loadedErrors;
                        }
                    }
                    catch (FormatException) { PointErrors = null; }
                    catch (OverflowException) { PointErrors = null; }
                }
                return true;
            }
            catch (Exception ex) { Clear(); error = ex.Message; return false; }
        }

        public void Clear()
        {
            _h = null;
            RmsError = 0.0;
            PointErrors = null;
        }

        private static void AccumulateNormal(double[,] ata, double[] atb, double[] row, double value)
        {
            for (int i = 0; i < 8; i++)
            {
                atb[i] += row[i] * value;
                for (int j = 0; j < 8; j++) ata[i, j] += row[i] * row[j];
            }
        }

        private static bool SolveLinearSystem(double[,] input, double[] rhs, out double[] solution)
        {
            const int n = 8;
            double[,] a = (double[,])input.Clone();
            double[] b = (double[])rhs.Clone();
            solution = new double[n];
            for (int col = 0; col < n; col++)
            {
                int pivot = col;
                double best = Math.Abs(a[col, col]);
                for (int row = col + 1; row < n; row++)
                {
                    double candidate = Math.Abs(a[row, col]);
                    if (candidate > best) { best = candidate; pivot = row; }
                }
                if (best < 1e-10) return false;
                if (pivot != col)
                {
                    for (int j = col; j < n; j++) { double t = a[col, j]; a[col, j] = a[pivot, j]; a[pivot, j] = t; }
                    double tb = b[col]; b[col] = b[pivot]; b[pivot] = tb;
                }
                double divisor = a[col, col];
                for (int j = col; j < n; j++) a[col, j] /= divisor;
                b[col] /= divisor;
                for (int row = 0; row < n; row++)
                {
                    if (row == col) continue;
                    double factor = a[row, col];
                    if (Math.Abs(factor) < 1e-15) continue;
                    for (int j = col; j < n; j++) a[row, j] -= factor * a[col, j];
                    b[row] -= factor * b[col];
                }
            }
            Array.Copy(b, solution, n);
            return solution.All(Finite);
        }

        private static bool Finite(double value) { return !Double.IsNaN(value) && !Double.IsInfinity(value); }
        private static double Clamp(double value, double min, double max) { return Math.Max(min, Math.Min(max, value)); }
    }
}
