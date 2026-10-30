using System;
using Microsoft.Kinect;

namespace KinectAirMouse
{
    /// <summary>
    /// Buffer temporal adaptativo para o depth do Kinect v1.
    ///
    /// Diferente da mediana de vários frames, não mistura posições diferentes da mão:
    /// - pequenas variações: suavização temporal leve;
    /// - salto grande: aceita imediatamente (movimento real/borda);
    /// - leitura inválida: mantém o último valor por poucos frames;
    /// - faixa configurada para não descartar a região próxima antes que o detector decida.
    /// </summary>
    public sealed class DepthTemporalBuffer
    {
        public const int MinMm = 650;
        public const int MaxMm = 4000;

        private const int StableDeltaMm = 18;
        private const int MaxHoleAge = 2;
        private readonly int _width;
        private readonly int _height;
        private readonly int[] _mm;
        private readonly byte[] _age;
        private readonly byte[] _player;
        private readonly byte[] _playerAge;

        public int FrameCount { get; private set; }
        public int Count { get { return Math.Min(FrameCount, 5); } }
        public int Width { get { return _width; } }
        public int Height { get { return _height; } }
        public int[] Mm { get { return _mm; } }

        /// <summary>PlayerIndex do Kinect por pixel (0 = não é pessoa). Estante/parede/objetos são 0.</summary>
        public byte[] Player { get { return _player; } }

        public DepthTemporalBuffer(int width, int height)
        {
            if (width < 1 || height < 1)
                throw new ArgumentOutOfRangeException("width");
            if (height < 1)
                throw new ArgumentOutOfRangeException("height");

            _width = width;
            _height = height;
            _mm = new int[width * height];
            _age = new byte[width * height];
            _player = new byte[width * height];
            _playerAge = new byte[width * height];
        }

        public void Reset()
        {
            Array.Clear(_mm, 0, _mm.Length);
            Array.Clear(_age, 0, _age.Length);
            Array.Clear(_player, 0, _player.Length);
            Array.Clear(_playerAge, 0, _playerAge.Length);
            FrameCount = 0;
        }

        public void Push(DepthImagePixel[] raw)
        {
            if (raw == null || raw.Length != _mm.Length)
                return;

            for (int i = 0; i < raw.Length; i++)
            {
                // DepthImagePixel.Depth já vem em milímetros; não é necessário
                // desempacotar o formato short usado por CopyPixelDataTo.
                int d = raw[i].Depth;

                // PlayerIndex pisca nas bordas da mão/dedos: segura o último por 2 frames.
                int pi = raw[i].PlayerIndex;
                if (pi > 0)
                {
                    _player[i] = (byte)pi;
                    _playerAge[i] = 0;
                }
                else if (_player[i] != 0 && _playerAge[i] < 2)
                {
                    _playerAge[i]++;
                }
                else
                {
                    _player[i] = 0;
                    _playerAge[i] = 0;
                }

                if (d < MinMm || d > MaxMm)
                    d = 0;

                int prev = _mm[i];

                if (d == 0)
                {
                    if (prev > 0 && _age[i] < MaxHoleAge)
                    {
                        _age[i]++;
                    }
                    else
                    {
                        _mm[i] = 0;
                        _age[i] = 0;
                    }
                    continue;
                }

                if (prev > 0)
                {
                    int delta = d - prev;
                    if (delta >= -StableDeltaMm && delta <= StableDeltaMm)
                        _mm[i] = (prev + d) >> 1;
                    else
                        _mm[i] = d;
                }
                else
                {
                    _mm[i] = d;
                }

                _age[i] = 0;
            }

            if (FrameCount < int.MaxValue)
                FrameCount++;
        }

        public int GetMm(int x, int y)
        {
            if (x < 0 || y < 0 || x >= _width || y >= _height)
                return 0;
            return _mm[y * _width + x];
        }

        // Compatibilidade com a versão v8. Agora retorna o depth já filtrado.
        public int GetMedianDepthMm(int x, int y)
        {
            return GetMm(x, y);
        }
    }
}
