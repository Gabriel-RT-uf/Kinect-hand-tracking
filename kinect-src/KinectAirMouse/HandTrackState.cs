using System;
using Microsoft.Kinect;

namespace KinectAirMouse
{
    /// <summary>
    /// Estado temporal do rastreamento da mão.
    /// Mantém uma posição filtrada para estabilizar a ROI e uma pequena predição
    /// para esconder perdas transitórias do skeleton/depth sem inventar um gesto.
    /// </summary>
    public sealed class HandTrackState
    {
        private bool _hasHand;
        private SkeletonPoint _hand;
        private SkeletonPoint _velocity;
        private double _lastHandTime;

        private bool _hasAnchor;
        private SkeletonPoint _anchor;
        private SkeletonPoint _anchorVelocity;
        private double _lastAnchorTime;

        public bool HasAnchor { get { return _hasAnchor; } }
        public double AnchorAgeMs(double nowMs)
        {
            if (!_hasAnchor) return double.PositiveInfinity;
            return Math.Max(0.0, nowMs - _lastAnchorTime);
        }

        /// <summary>Predicts the most recent skeleton hand briefly while the skeleton stream drops out.</summary>
        public bool TryPredictHand(double nowSeconds, double maxAgeSeconds, out SkeletonPoint predicted)
        {
            predicted = default(SkeletonPoint);
            if (!_hasHand) return false;
            double age = nowSeconds - _lastHandTime;
            if (age < 0.0 || age > maxAgeSeconds) return false;
            double dt = Math.Min(age, 0.22);
            predicted = Add(_hand, Scale(_velocity, dt));
            return true;
        }

        /// <summary>Rejects large anchor jumps while a recently confirmed hand lock exists.</summary>
        public bool IsUnexpectedAnchorJump(SkeletonPoint candidate, double nowMs, out double distanceMeters)
        {
            distanceMeters = 0.0;
            if (!_hasAnchor) return false;
            double ageMs = nowMs - _lastAnchorTime;
            if (ageMs < 0.0 || ageMs > 350.0) return false;
            distanceMeters = Distance(_anchor, candidate);
            double limit = 0.12 + Math.Min(0.20, (ageMs / 1000.0) * 0.70);
            return distanceMeters > limit;
        }

        public void Reset()
        {
            _hasHand = false;
            _hasAnchor = false;
            _hand = default(SkeletonPoint);
            _velocity = default(SkeletonPoint);
            _anchor = default(SkeletonPoint);
            _anchorVelocity = default(SkeletonPoint);
            _lastHandTime = 0.0;
            _lastAnchorTime = 0.0;
        }

        /// <summary>
        /// Filtra a posição do joint da mão. Movimento lento recebe mais suavização;
        /// movimentos rápidos passam com menos atraso.
        /// </summary>
        public SkeletonPoint FilterHand(SkeletonPoint raw, double nowSeconds)
        {
            if (!_hasHand)
            {
                _hasHand = true;
                _hand = raw;
                _velocity = default(SkeletonPoint);
                _lastHandTime = nowSeconds;
                return _hand;
            }

            double dt = nowSeconds - _lastHandTime;
            if (dt < 0.005 || dt > 0.30)
            {
                _hand = raw;
                _velocity = default(SkeletonPoint);
                _lastHandTime = nowSeconds;
                return _hand;
            }

            SkeletonPoint predicted = Add(_hand, Scale(_velocity, dt));
            double speed = Distance(_hand, raw) / dt;

            // 0.16 parado -> 0.72 em movimento rápido.
            double alpha = 0.16 + Math.Min(0.56, speed * 0.14);
            // Mantém a predição só para reduzir tremor; não deixa um salto de skeleton
            // contaminar a ROI inteira instantaneamente.
            SkeletonPoint target = Lerp(raw, predicted, 0.20);
            _hand = Lerp(_hand, target, alpha);

            SkeletonPoint instantVelocity = Scale(Sub(raw, _hand), 1.0 / Math.Max(0.001, dt));
            instantVelocity = ClampVelocity(instantVelocity, 1.8);
            _velocity = Lerp(_velocity, instantVelocity, 0.35);
            _lastHandTime = nowSeconds;
            return _hand;
        }

        /// <summary>Confirma um centro de palma/âncora medido pelo detector.</summary>
        public void ConfirmAnchor(SkeletonPoint anchor, double nowMs, double confidence)
        {
            if (!_hasAnchor)
            {
                _hasAnchor = true;
                _anchor = anchor;
                _anchorVelocity = default(SkeletonPoint);
                _lastAnchorTime = nowMs;
                return;
            }

            double dt = (nowMs - _lastAnchorTime) / 1000.0;
            if (dt < 0.01 || dt > 0.50)
            {
                _anchor = anchor;
                _anchorVelocity = default(SkeletonPoint);
                _lastAnchorTime = nowMs;
                return;
            }

            SkeletonPoint instant = Scale(Sub(anchor, _anchor), 1.0 / dt);
            instant = ClampVelocity(instant, 2.2);
            double c = Math.Max(0.0, Math.Min(1.0, confidence));
            double alpha = 0.22 + 0.52 * c;
            _anchor = Lerp(_anchor, anchor, alpha);
            _anchorVelocity = Lerp(_anchorVelocity, instant, 0.30 + 0.35 * c);
            _lastAnchorTime = nowMs;
        }

        /// <summary>
        /// Em uma perda curta, prediz a última âncora. Após 240 ms entrega o fallback bruto
        /// para evitar que o cursor “ande sozinho”.
        /// </summary>
        public SkeletonPoint GetAnchorOrFallback(SkeletonPoint fallback, double nowMs, out bool predicted)
        {
            predicted = false;
            if (!_hasAnchor)
                return fallback;

            double ageMs = nowMs - _lastAnchorTime;
            if (ageMs < 0.0 || ageMs > 240.0)
                return fallback;

            double dt = ageMs / 1000.0;
            SkeletonPoint p = Add(_anchor, Scale(_anchorVelocity, Math.Min(dt, 0.18)));
            double fade = 1.0 - Math.Min(1.0, ageMs / 240.0);
            // Quanto mais velha a previsão, mais ela converge para o joint atual.
            p = Lerp(fallback, p, 0.35 + 0.60 * fade);
            predicted = true;
            return p;
        }

        /// <summary>
        /// Última âncora medida, se ainda for recente. Diferente de GetAnchorOrFallback, NÃO
        /// devolve o joint de mão do skeleton (que pode estar no cotovelo): se não há âncora
        /// recente, retorna false e o cursor simplesmente para.
        /// </summary>
        public bool TryGetRecentAnchor(double nowMs, double maxAgeMs, out SkeletonPoint anchor)
        {
            anchor = default(SkeletonPoint);
            if (!_hasAnchor) return false;
            double ageMs = nowMs - _lastAnchorTime;
            if (ageMs < 0.0 || ageMs > maxAgeMs) return false;
            double dt = Math.Min(ageMs / 1000.0, 0.18);
            anchor = Add(_anchor, Scale(_anchorVelocity, dt));
            return true;
        }

        private static SkeletonPoint Lerp(SkeletonPoint a, SkeletonPoint b, double t)
        {
            t = Math.Max(0.0, Math.Min(1.0, t));
            SkeletonPoint p = new SkeletonPoint();
            p.X = (float)(a.X + (b.X - a.X) * t);
            p.Y = (float)(a.Y + (b.Y - a.Y) * t);
            p.Z = (float)(a.Z + (b.Z - a.Z) * t);
            return p;
        }

        private static SkeletonPoint Add(SkeletonPoint a, SkeletonPoint b)
        {
            SkeletonPoint p = new SkeletonPoint();
            p.X = a.X + b.X;
            p.Y = a.Y + b.Y;
            p.Z = a.Z + b.Z;
            return p;
        }

        private static SkeletonPoint Sub(SkeletonPoint a, SkeletonPoint b)
        {
            SkeletonPoint p = new SkeletonPoint();
            p.X = a.X - b.X;
            p.Y = a.Y - b.Y;
            p.Z = a.Z - b.Z;
            return p;
        }

        private static SkeletonPoint Scale(SkeletonPoint a, double s)
        {
            SkeletonPoint p = new SkeletonPoint();
            p.X = (float)(a.X * s);
            p.Y = (float)(a.Y * s);
            p.Z = (float)(a.Z * s);
            return p;
        }

        private static double Distance(SkeletonPoint a, SkeletonPoint b)
        {
            double x = a.X - b.X, y = a.Y - b.Y, z = a.Z - b.Z;
            return Math.Sqrt(x * x + y * y + z * z);
        }

        private static SkeletonPoint ClampVelocity(SkeletonPoint v, double maxSpeed)
        {
            double speed = Distance(v, default(SkeletonPoint));
            if (speed <= maxSpeed || speed < 1e-6)
                return v;
            return Scale(v, maxSpeed / speed);
        }
    }
}
