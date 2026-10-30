using System;

namespace KinectAirMouse
{
    /// <summary>
    /// Filtro "1 Euro" (Casiez et al.). Corta o tremor quando a mão está quase parada
    /// e, quando a mão se move rápido, aumenta a frequência de corte para não criar atraso.
    /// É o ajuste padrão para cursor controlado por tracking ruidoso.
    ///
    /// Trabalha com coordenadas normalizadas (0..1):
    ///  - minCutoff: menor = mais suave parado (e mais lento para começar a andar);
    ///  - beta:      maior = responde mais rápido em movimento rápido.
    /// </summary>
    public sealed class OneEuroFilter
    {
        private readonly double _minCutoff;
        private readonly double _beta;
        private readonly double _derivativeCutoff;

        private bool _initialized;
        private double _lastValue;
        private double _lastDerivative;
        private double _lastTime;

        public OneEuroFilter(double minCutoff, double beta, double derivativeCutoff)
        {
            _minCutoff = Math.Max(0.001, minCutoff);
            _beta = Math.Max(0.0, beta);
            _derivativeCutoff = Math.Max(0.001, derivativeCutoff);
        }

        public void Reset()
        {
            _initialized = false;
        }

        public double Filter(double value, double timeSeconds)
        {
            if (!_initialized)
            {
                _initialized = true;
                _lastValue = value;
                _lastDerivative = 0.0;
                _lastTime = timeSeconds;
                return value;
            }

            double dt = timeSeconds - _lastTime;
            if (dt < 1e-4)
                return _lastValue;
            if (dt > 0.25)
            {
                _lastTime = timeSeconds;
                _lastValue = value;
                _lastDerivative = 0.0;
                return value;
            }
            _lastTime = timeSeconds;

            double derivative = (value - _lastValue) / dt;
            double aD = SmoothingFactor(_derivativeCutoff, dt);
            double derivativeHat = aD * derivative + (1.0 - aD) * _lastDerivative;

            double cutoff = _minCutoff + _beta * Math.Abs(derivativeHat);
            double a = SmoothingFactor(cutoff, dt);
            double hat = a * value + (1.0 - a) * _lastValue;

            _lastValue = hat;
            _lastDerivative = derivativeHat;
            return hat;
        }

        private static double SmoothingFactor(double cutoff, double dt)
        {
            double tau = 1.0 / (2.0 * Math.PI * cutoff);
            return 1.0 / (1.0 + tau / dt);
        }
    }
}
