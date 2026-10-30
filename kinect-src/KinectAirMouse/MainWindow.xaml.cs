using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;
using Microsoft.Kinect;

namespace KinectAirMouse
{
    public partial class MainWindow : Window
    {
        private sealed class SensorFramePacket
        {
            public readonly byte[] ColorPixels;
            public readonly DepthImagePixel[] DepthPixels;
            public readonly Skeleton[] Skeletons;
            public bool InUse;

            public SensorFramePacket(int colorLength, int depthLength, int skeletonLength)
            {
                ColorPixels = new byte[colorLength];
                DepthPixels = new DepthImagePixel[depthLength];
                Skeletons = new Skeleton[skeletonLength];
            }
        }

        private readonly object _framePacketGate = new object();
        private SensorFramePacket[] _framePacketPool;
        private SensorFramePacket _pendingFramePacket;
        private bool _uiFrameDrainQueued;
        private bool _isClosing;
        // "Tela no ar" relativa ao OMBRO (funciona em qualquer posição do quarto, não só
        // com o corpo centrado no Kinect). Medidas em metros.
        private const double AirWidth = 0.50;
        private const double AirHeight = 0.28;
        private const double AirOffsetX = 0.14;    // centro deslocado para o lado da mão ativa
        private const double AirOffsetY = -0.10;   // centro um pouco abaixo da linha do ombro

        // Só rastreia quando a mão está estendida à frente do corpo (evita braço/camiseta em repouso).
        private const double ForwardMinMeters = 0.15;
        private const double HandBelowShoulderMax = 0.45;

        private const int FreezeAfterClickMilliseconds = 300;
        private const double PreTapLookbackMilliseconds = 220;

        private const int TapWindowMilliseconds = 220; // Detector depth legado; não alterar junto com a IA.
        private const int AiTapWindowMilliseconds = 420; // Mais tolerante a ~15 inferências/s.
        private const int AiClickGestureGraceMilliseconds = 180; // Tolera uma breve oscilação dos landmarks.
        private const int ClickCooldownMilliseconds = 550;

        private KinectSensor _sensor;
        private WriteableBitmap _colorBitmap;
        private WriteableBitmap _depthBitmap;
        private WriteableBitmap _maskBitmap;
        private byte[] _colorPixels;
        private DepthImagePixel[] _depthPixels;
        private ColorImagePoint[] _depthToColorPoints;
        private int[] _colorToDepthIndex;
        private bool _colorToDepthLookupValid;
        private byte[] _depthColors;
        private Skeleton[] _skeletons;
        private DepthTemporalBuffer _depthTemporal;

        private double _smoothX = 0.5;
        private double _smoothY = 0.5;
        private double _lastClickMs = Double.NegativeInfinity;
        private int _depthPaintCounter;
        private readonly Stopwatch _clock = Stopwatch.StartNew();

        private OneEuroFilter _cursorXFilter;
        private OneEuroFilter _cursorYFilter;
        private readonly Queue<double> _aiRecentInferenceMs = new Queue<double>();
        private int _aiLastPerformanceFrameId = -1;
        private int _aiStride = 2;
        private int _aiModelComplexity = -1;
        private int _aiZoomModelComplexity = -1;

        private readonly Queue<ZSample> _zHistory = new Queue<ZSample>();
        private readonly Queue<FingerSample> _fingerHistory = new Queue<FingerSample>();
        // Estado do rastreamento da mão por depth (v12).
        private bool _hasCtx;
        private ArmContext _lastCtx;
        private double _ctxTimeMs;
        private SkeletonPoint _ctxShoulderSk;
        private double _rightImgSign = -1.0;       // +x do depth = direita do usuário? (aprendido dos ombros)
        private int _lockedSide;                   // modo automático: 0 livre, +1 direita, -1 esquerda
        private int _activeSide = 1;
        private int _foundStreak;
        private int _notFoundFrames;
        private bool _hasPrevTip;
        private double _prevTipX, _prevTipY, _prevTipZ, _prevTipMs;
        private int _skeletonLostFramesCtx;

        private double _rightAxisSign = -1.0;      // sinal de +X que corresponde à DIREITA do usuário
        private double _freezeCursorUntilMs;
        private readonly List<CursorSample> _cursorHistory = new List<CursorSample>();
        private readonly HandTrackState _handTrack = new HandTrackState();

        // MediaPipe AI mode (v13): RGB landmarks are the primary hand detector.
        // Depth contributes metric Z/tap when valid; skeleton is context only.
        private HandLandmarkClient _aiClient;
        private int _aiSubmitCounter;
        private int _aiFrameSequence;
        private int _lastAiProcessedFrameId = -1;
        private AiTrackedHand _aiSelectedHand;
        // Keeps only the last position for re-association after a missed inference frame.
        // It is never drawn/moved as a live hand while the detector reports no hand.
        private AiTrackedHand _aiAssociationHand;
        private int _aiSelectedSide;
        private int _aiLockedSide;
        private double _aiLastSeenMs;
        private int _aiFoundStreak;
        private int _aiStableFingerCount;
        private bool _aiLastVGesture;
        private bool _aiTapLatched;
        private int _aiReleaseFrames;
        private double _aiTapBaseline;
        private bool _aiTapLatchedUsedDepth;
        // 1 = indicador, 2 = V; conserva a intenção durante uma falha curta de classificação.
        private int _aiLastClickGestureType;
        private double _aiLastClickGestureMs = Double.NegativeInfinity;
        private bool _aiPendingTap;
        private double _aiPendingTapMs;
        private int _aiPendingTapType;
        private bool _aiLastPushUsedDepth;
        private bool _aiPushSignalAvailable;
        private bool _aiPushSignalHeld;
        private double _aiLastValidTipDepthMm;
        private double _aiLastValidTipDepthMs = Double.NegativeInfinity;
        private double _aiLastValidTipX = Double.NaN;
        private double _aiLastValidTipY = Double.NaN;
        private const double AiDepthHoldMilliseconds = 120.0;
        private const double AiDepthHoldMaxDrift = 0.055;
        private string _aiLastClickLabel = "";
        private double _aiLastClickMs;
        // Contact-click state is intentionally independent from the Air Tap state machine.
        // 1 = index+middle contact (left); 2 = index+middle+ring cluster (right).
        private int _contactCandidateType;
        private int _contactCandidateFrames;
        private double _contactCandidateSinceMs;
        private int _contactLatchedType;
        private int _contactReleaseFrames;
        private string _contactGestureStatus = "aberto";
        private const int ContactConfirmFrames = 2;
        private const int ContactReleaseConfirmFrames = 2;
        private const double ContactPairReleaseRatio = 0.35;
        private const double ContactTripleReleaseRatio = 0.34;
        private const double ContactCandidateTimeoutMs = 420.0;
        private readonly Queue<AiTapSample> _aiTapHistory = new Queue<AiTapSample>();
        private readonly List<Line> _aiConnectionLines = new List<Line>();
        private readonly List<Ellipse> _aiLandmarkDots = new List<Ellipse>();
        private int _aiLockedSkeletonId = -1;
        private string _aiLastRejectReason = "";
        private string _aiPythonPath;
        private string _aiScriptPath;
        private string _aiRestartError = "";
        private double _aiNextRestartMs;
        private int _aiRestartAttempts;
        private AiDepthSnapshot[] _aiDepthSnapshots;
        private AiDepthSnapshot _aiCurrentDepthSnapshot;
        private int _aiDepthSnapshotWrite;
        private readonly int[] _depthSamplesScratch = new int[25];
        private ScreenCalibrationModel _screenCalibration;
        private ScreenCalibrationWindow _calibrationWindow;
        private readonly List<Point> _calibrationSourcePoints = new List<Point>();
        private readonly List<Point> _calibrationTargetPoints = new List<Point>();
        private readonly Queue<IndexTipObservation> _aiIndexTipHistory = new Queue<IndexTipObservation>();
        private bool _isCalibratingScreen;
        private double _fpsWindowStartMs;
        private int _framesInFpsWindow;
        private double _inputFps;

        private struct IndexTipObservation
        {
            public double TimeMs;
            public double X, Y;
        }

        private struct AiTapSample
        {
            public double TimeMs;
            public double Push;
            public bool UsedDepth;
        }

        private struct CursorSample
        {
            public double TimeMs;
            public double X, Y;
            public int Fingers;
        }

        private struct ZSample
        {
            public double TimeMs;
            public float Z;
        }

        private struct FingerSample
        {
            public int Count;
            public double Confidence;
        }

        public MainWindow()
        {
            InitializeComponent();
            double minCutoff = ReadEnvDouble("ARCO_MIN_CUTOFF", 0.90);
            double beta = ReadEnvDouble("ARCO_BETA", 0.65);
            _cursorXFilter = new OneEuroFilter(minCutoff, beta, 1.0);
            _cursorYFilter = new OneEuroFilter(minCutoff, beta, 1.0);
            InitializeAiOverlay();
            _screenCalibration = new ScreenCalibrationModel();
            string calibrationLoadError;
            if (_screenCalibration.Load(GetScreenCalibrationPath(), out calibrationLoadError))
                CalibrationStatusText.Text = "Calibração carregada · erro médio " + (_screenCalibration.RmsError * 100.0).ToString("0.0") + "% da tela. Refaça se mover o Kinect/TV.";
            else
                CalibrationStatusText.Text = "Sem calibração salva. Calibre com a TV em modo Duplicar (Win+P).";
            Loaded += delegate
            {
                StartHandAi();
                StartSensor();
            };
        }

        private void StartHandAi()
        {
            string script = null;
            string python = null;
            DirectoryInfo dir = new DirectoryInfo(AppDomain.CurrentDomain.BaseDirectory);
            while (dir != null)
            {
                string aiDir = System.IO.Path.Combine(dir.FullName, "tools", "ai");
                string candidateScript = System.IO.Path.Combine(aiDir, "hand_landmark_server.py");
                string candidatePython = System.IO.Path.Combine(aiDir, ".venv", "Scripts", "python.exe");
                if (File.Exists(candidateScript) && File.Exists(candidatePython))
                {
                    script = candidateScript;
                    python = candidatePython;
                    break;
                }
                dir = dir.Parent;
            }

            if (script == null || python == null)
            {
                AiSetupText.Text = "IA não instalada. Execute INSTALAR-IA.bat na raiz do projeto e reabra o Arco.";
                return;
            }

            _aiScriptPath = script;
            _aiPythonPath = python;
            string error;
            if (TryStartHandAiClient(out error))
            {
                _aiRestartAttempts = 0;
                _aiRestartError = "";
                _aiNextRestartMs = _clock.Elapsed.TotalMilliseconds + 3000.0;
                AiSetupText.Text = "IA MediaPipe local iniciando; configuração do modelo será exibida após READY.";
            }
            else
            {
                _aiRestartError = error;
                _aiNextRestartMs = _clock.Elapsed.TotalMilliseconds + 3000.0;
                AiSetupText.Text = "IA indisponível: " + error;
            }
        }

        private bool TryStartHandAiClient(out string error)
        {
            error = "";
            HandLandmarkClient candidate = new HandLandmarkClient();
            if (!candidate.Start(_aiPythonPath, _aiScriptPath, out error))
            {
                candidate.Dispose();
                return false;
            }
            _aiClient = candidate;
            return true;
        }

        private void TryRestartHandAi(double nowMs)
        {
            if ((_aiClient != null && _aiClient.IsRunning) ||
                String.IsNullOrEmpty(_aiPythonPath) || String.IsNullOrEmpty(_aiScriptPath) ||
                nowMs < _aiNextRestartMs)
                return;

            // Reserve the next retry slot before launching. If Python exits immediately,
            // the next frame respects exponential backoff instead of retrying every 33 ms.
            _aiRestartAttempts++;
            int retryExponent = Math.Min(4, Math.Max(0, _aiRestartAttempts - 1));
            double retryDelayMs = Math.Min(30000.0, 3000.0 * Math.Pow(2.0, retryExponent));
            _aiNextRestartMs = nowMs + retryDelayMs;

            if (_aiClient != null)
            {
                try { _aiClient.Dispose(); }
                catch (Exception ex) { Trace.WriteLine("Arco: erro descartando MediaPipe antigo: " + ex.Message); }
                _aiClient = null;
            }

            string error;
            if (TryStartHandAiClient(out error))
            {
                _aiRestartError = "";
                _aiCurrentDepthSnapshot = null;
                _aiSelectedHand = null;
                _aiAssociationHand = null;
                ResetAiDepthHold();
                _aiPushSignalAvailable = false;
                _aiFoundStreak = 0;
                _aiStableFingerCount = 0;
                _lastAiProcessedFrameId = -1;
                _aiLastPerformanceFrameId = -1;
                _aiRecentInferenceMs.Clear();
                _aiStride = 2;
                _aiModelComplexity = -1;
                _aiZoomModelComplexity = -1;
                _fingerHistory.Clear();
                ResetAiTapState();
                AiSetupText.Text = "Servidor MediaPipe reiniciado; aguardando novo frame…";
            }
            else
            {
                _aiRestartError = error;
                int exponent = Math.Min(4, Math.Max(0, _aiRestartAttempts - 1));
                double delayMs = Math.Min(30000.0, 3000.0 * Math.Pow(2.0, exponent));
                _aiNextRestartMs = nowMs + delayMs;
            }
        }

        private void InitializeAiOverlay()
        {
            for (int i = 0; i < HandLandmarkMath.Connections.GetLength(0); i++)
            {
                Line line = new Line();
                line.Stroke = Brushes.LawnGreen;
                line.StrokeThickness = 2.0;
                line.Opacity = 0.92;
                line.Visibility = Visibility.Collapsed;
                _aiConnectionLines.Add(line);
                Overlay.Children.Add(line);
            }
            for (int i = 0; i < 21; i++)
            {
                Ellipse dot = new Ellipse();
                dot.Width = 6.0;
                dot.Height = 6.0;
                dot.Fill = Brushes.White;
                dot.Stroke = Brushes.LawnGreen;
                dot.StrokeThickness = 1.0;
                dot.Visibility = Visibility.Collapsed;
                _aiLandmarkDots.Add(dot);
                Overlay.Children.Add(dot);
            }
            Panel.SetZIndex(HandMark, 100);
            Panel.SetZIndex(IndexTipMark, 120);
        }

        private void StartSensor()
        {
            try
            {
                _sensor = KinectSensor.KinectSensors
                    .FirstOrDefault(s => s.Status == KinectStatus.Connected);

                if (_sensor == null)
                {
                    StatusText.Text = "Nenhum Kinect conectado. Confira a fonte e o USB.";
                    return;
                }

                _sensor.ColorStream.Enable(ColorImageFormat.RgbResolution640x480Fps30);
                _sensor.DepthStream.Enable(DepthImageFormat.Resolution320x240Fps30);
                _sensor.DepthStream.Range = DepthRange.Default;
                _sensor.SkeletonStream.EnableTrackingInNearRange = false;
                _sensor.SkeletonStream.TrackingMode = SeatedBox.IsChecked == true
                    ? SkeletonTrackingMode.Seated : SkeletonTrackingMode.Default;
                // Suavização leve do esqueleto (o One Euro no cursor faz o resto).
                _sensor.SkeletonStream.Enable(new TransformSmoothParameters
                {
                    Smoothing = 0.4f,
                    Correction = 0.5f,
                    Prediction = 0.4f,
                    JitterRadius = 0.04f,
                    MaxDeviationRadius = 0.04f
                });

                _colorPixels = new byte[_sensor.ColorStream.FramePixelDataLength];
                _depthPixels = new DepthImagePixel[_sensor.DepthStream.FramePixelDataLength];
                _depthToColorPoints = new ColorImagePoint[_sensor.DepthStream.FramePixelDataLength];
                _colorToDepthIndex = new int[640 * 480];
                _aiDepthSnapshots = new AiDepthSnapshot[10];
                for (int i = 0; i < _aiDepthSnapshots.Length; i++)
                    _aiDepthSnapshots[i] = new AiDepthSnapshot();
                _aiDepthSnapshotWrite = 0;
                _depthColors = new byte[_sensor.DepthStream.FramePixelDataLength * 4];
                _skeletons = new Skeleton[_sensor.SkeletonStream.FrameSkeletonArrayLength];
                _framePacketPool = new SensorFramePacket[3];
                for (int i = 0; i < _framePacketPool.Length; i++)
                    _framePacketPool[i] = new SensorFramePacket(
                        _sensor.ColorStream.FramePixelDataLength,
                        _sensor.DepthStream.FramePixelDataLength,
                        _sensor.SkeletonStream.FrameSkeletonArrayLength);
                _depthTemporal = new DepthTemporalBuffer(320, 240);

                _colorBitmap = new WriteableBitmap(640, 480, 96, 96, System.Windows.Media.PixelFormats.Bgr32, null);
                _depthBitmap = new WriteableBitmap(320, 240, 96, 96, System.Windows.Media.PixelFormats.Bgra32, null);
                _maskBitmap = new WriteableBitmap(
                    FingerDetector.DebugSize,
                    FingerDetector.DebugSize,
                    96, 96, System.Windows.Media.PixelFormats.Gray8, null);

                ColorImage.Source = _colorBitmap;
                DepthImage.Source = _depthBitmap;
                HandMaskImage.Source = _maskBitmap;

                _sensor.AllFramesReady += Sensor_AllFramesReady;
                _sensor.Start();
                StatusText.Text = "Kinect ligado. Escolha a mão alvo e estenda-a à frente do corpo.";
            }
            catch (Exception ex)
            {
                StatusText.Text = "Falha ao iniciar o Kinect: " + ex.Message;
                StopSensor();
            }
        }

        private void Sensor_AllFramesReady(object sender, AllFramesReadyEventArgs e)
        {
            // Copy Kinect-owned frames immediately, then coalesce pending work to the latest packet.
            // All WPF controls/bitmaps and the tracking pipeline are updated only on the UI dispatcher.
            try
            {
                using (var color = e.OpenColorImageFrame())
                using (var depth = e.OpenDepthImageFrame())
                using (var skeleton = e.OpenSkeletonFrame())
                {
                    if (color == null || depth == null || skeleton == null)
                        return;

                    SensorFramePacket packet = AcquireFramePacket();
                    if (packet == null)
                        return; // bounded pool is busy; drop this frame rather than build a queue

                    try
                    {
                        color.CopyPixelDataTo(packet.ColorPixels);
                        depth.CopyDepthImagePixelDataTo(packet.DepthPixels);
                        skeleton.CopySkeletonDataTo(packet.Skeletons);
                    }
                    catch (Exception ex)
                    {
                        ReleaseFramePacket(packet);
                        Trace.WriteLine("Arco: falha ao copiar frame Kinect: " + ex.Message);
                        return;
                    }

                    QueueFramePacket(packet);
                }
            }
            catch (Exception ex)
            {
                Trace.WriteLine("Arco: exceção no callback AllFramesReady: " + ex.Message);
            }
        }

        private SensorFramePacket AcquireFramePacket()
        {
            lock (_framePacketGate)
            {
                if (_isClosing || _framePacketPool == null)
                    return null;
                for (int i = 0; i < _framePacketPool.Length; i++)
                {
                    SensorFramePacket packet = _framePacketPool[i];
                    if (!packet.InUse)
                    {
                        packet.InUse = true;
                        return packet;
                    }
                }
            }
            return null;
        }

        private void ReleaseFramePacket(SensorFramePacket packet)
        {
            if (packet == null) return;
            lock (_framePacketGate) packet.InUse = false;
        }

        private void QueueFramePacket(SensorFramePacket packet)
        {
            bool schedule = false;
            lock (_framePacketGate)
            {
                if (_isClosing)
                {
                    packet.InUse = false;
                    return;
                }

                // Latest-only slot: discard the older frame if the dispatcher is still busy.
                if (_pendingFramePacket != null)
                    _pendingFramePacket.InUse = false;
                _pendingFramePacket = packet;
                if (!_uiFrameDrainQueued)
                {
                    _uiFrameDrainQueued = true;
                    schedule = true;
                }
            }

            if (schedule)
                ScheduleFrameDrain();
        }

        private void ScheduleFrameDrain()
        {
            try
            {
                Dispatcher.BeginInvoke(new Action(DrainPendingFramePacket));
            }
            catch (Exception ex)
            {
                lock (_framePacketGate)
                {
                    if (_pendingFramePacket != null)
                    {
                        _pendingFramePacket.InUse = false;
                        _pendingFramePacket = null;
                    }
                    _uiFrameDrainQueued = false;
                }
                Trace.WriteLine("Arco: não foi possível agendar atualização da interface: " + ex.Message);
            }
        }

        private void DrainPendingFramePacket()
        {
            SensorFramePacket packet;
            lock (_framePacketGate)
            {
                if (_isClosing)
                {
                    if (_pendingFramePacket != null)
                    {
                        _pendingFramePacket.InUse = false;
                        _pendingFramePacket = null;
                    }
                    _uiFrameDrainQueued = false;
                    return;
                }
                packet = _pendingFramePacket;
                _pendingFramePacket = null;
                if (packet == null)
                {
                    _uiFrameDrainQueued = false;
                    return;
                }
            }

            try
            {
                ProcessFramePacket(packet);
            }
            catch (Exception ex)
            {
                Trace.WriteLine("Arco: erro processando frame Kinect na UI: " + ex);
                try { StatusText.Text = "Erro processando frame: " + ex.Message; }
                catch (Exception uiEx) { Trace.WriteLine("Arco: não foi possível exibir o erro: " + uiEx.Message); }
            }
            finally
            {
                bool scheduleAgain;
                lock (_framePacketGate)
                {
                    packet.InUse = false;
                    scheduleAgain = !_isClosing && _pendingFramePacket != null;
                    if (!scheduleAgain)
                        _uiFrameDrainQueued = false;
                }
                if (scheduleAgain)
                    ScheduleFrameDrain();
            }
        }

        private void ProcessFramePacket(SensorFramePacket packet)
        {
            if (packet == null || _colorPixels == null || _depthPixels == null || _skeletons == null)
                return;

            Buffer.BlockCopy(packet.ColorPixels, 0, _colorPixels, 0, _colorPixels.Length);
            Array.Copy(packet.DepthPixels, _depthPixels, _depthPixels.Length);
            Array.Copy(packet.Skeletons, _skeletons, _skeletons.Length);
            _colorBitmap.WritePixels(
                new Int32Rect(0, 0, 640, 480), _colorPixels, 640 * 4, 0);

            // Temporal depth always receives each frame; the more expensive inverse lookup is
            // built only for RGB frames actually submitted to MediaPipe below.
            _depthTemporal.Push(_depthPixels);

            _depthPaintCounter++;
            if (_depthPaintCounter % 2 == 0)
            {
                PaintDepth();
                _depthBitmap.WritePixels(
                    new Int32Rect(0, 0, 320, 240), _depthColors, 320 * 4, 0);
            }

            double nowMs = _clock.Elapsed.TotalMilliseconds;
            double nowSeconds = nowMs / 1000.0;
            UpdateInputFps(nowMs);

            // Inferência assíncrona: envia no máximo 15 RGB frames/s e nunca deixa fila antiga crescer.
            _aiSubmitCounter++;
            if (UseAiBox.IsChecked == true && _aiClient != null && _aiClient.IsRunning && _aiSubmitCounter % _aiStride == 0)
            {
                UpdateColorToDepthLookup();
                int frameId = ++_aiFrameSequence;
                CaptureAiDepthSnapshot(frameId);
                _aiClient.SubmitFrame(_colorPixels, frameId);
            }

            // No modo IA, a detecção RGB é primária. Não usamos depth-arm como fallback automático,
            // pois esse fallback era a origem dos locks falsos em camiseta/estante.
            if (UseAiBox.IsChecked == true)
            {
                ProcessAiTracking(nowMs, nowSeconds);
                UpdateCalibrationLivePreview();
                return;
            }

            // 1) Referência do corpo = OMBRO (o joint mais estável do Kinect v1). O joint de
            //    mão NÃO é usado: ele troca de lado, cai no cotovelo e some perto do sensor.
            //    Se o skeleton piscar, a última referência vale por até 1,5 s.
            Skeleton tracked = SelectBestSkeleton(_skeletons);
            ArmContext ctx = default(ArmContext);
            bool haveCtx = false;
            if (tracked != null && TryBuildArmContext(tracked, out ctx))
            {
                _lastCtx = ctx;
                _hasCtx = true;
                _ctxTimeMs = nowMs;
                _skeletonLostFramesCtx = 0;
                haveCtx = true;
                UpdateRightAxis(tracked);
            }
            else
            {
                _skeletonLostFramesCtx++;
                if (_hasCtx && nowMs - _ctxTimeMs <= 1500.0)
                {
                    ctx = _lastCtx;
                    haveCtx = true;
                }
            }

            if (!haveCtx)
            {
                HandMark.Visibility = Visibility.Collapsed;
                DepthRoi.Visibility = Visibility.Collapsed;
                UpdateMaskPreview(null);
                if (_skeletonLostFramesCtx > 12)
                    ResetGestureState();
                GestureText.Text = "Corpo não detectado: sente-se de frente para o Kinect (1,2–2 m) com os ombros visíveis.";
                StatusText.Text = "Sem referência de corpo (ombros).";
                return;
            }

            // 2) Mão alvo. Fixa nos modos 0/1; no automático trava no primeiro lado achado.
            int mode = SelectedHandMode;
            int target = mode == 0 ? 1 : (mode == 1 ? -1 : _lockedSide);
            ctx.TargetSide = target;
            ctx.HasPrev = _hasPrevTip && nowMs - _prevTipMs <= 500.0;
            ctx.PrevX = _prevTipX;
            ctx.PrevY = _prevTipY;
            ctx.PrevZ = _prevTipZ;

            // 3) Acha o braço/mão no depth (PlayerIndex + distância ao ombro).
            FingerAnalysis finger = FingerDetector.AnalyzeArm(ctx, _depthTemporal);

            SkeletonPoint anchor = default(SkeletonPoint);
            bool haveAnchor = false;
            bool predictedAnchor = false;

            if (finger.HandFound)
            {
                SkeletonPoint measured;
                bool ok = finger.BlindZone
                    ? TryBlindAnchor(finger, out measured)
                    : TryPalmAnchor(finger, out measured);

                double jumpMeters = 0.0;
                if (!ok)
                {
                    finger.HandFound = false;
                    finger.Reason = "falha ao converter a palma para 3D";
                }
                else if (_handTrack.IsUnexpectedAnchorJump(measured, nowMs, out jumpMeters))
                {
                    finger.HandFound = false;
                    finger.Count = 0;
                    finger.Confidence = Math.Min(finger.Confidence, 0.25);
                    finger.Reason = "salto espacial rejeitado (" + jumpMeters.ToString("0.00") + " m)";
                }
                else
                {
                    anchor = measured;
                    haveAnchor = true;
                    _handTrack.ConfirmAnchor(measured, nowMs, finger.Confidence);
                }
            }

            if (finger.HandFound)
            {
                _foundStreak++;
                _notFoundFrames = 0;
                _hasPrevTip = true;
                _prevTipX = finger.TipMmX;
                _prevTipY = finger.TipMmY;
                _prevTipZ = finger.TipMmZ;
                _prevTipMs = nowMs;
                _activeSide = finger.Side != 0 ? finger.Side : _activeSide;
                if (mode == 2 && _lockedSide == 0)
                    _lockedSide = finger.Side;
            }
            else
            {
                _foundStreak = 0;
                _notFoundFrames++;
                if (_notFoundFrames > 12)
                {
                    _hasPrevTip = false;
                    if (mode == 2) _lockedSide = 0;
                }
            }
            if (target != 0)
                _activeSide = target;

            // Perda curta: usa só a última palma MEDIDA (nunca o joint de mão do skeleton).
            if (!haveAnchor)
            {
                predictedAnchor = _handTrack.TryGetRecentAnchor(nowMs, 400.0, out anchor);
                haveAnchor = predictedAnchor;
            }

            UpdateMaskPreview(finger.DebugMask);

            if (haveAnchor)
            {
                DrawHandMark(anchor);
                DrawDepthRoi(anchor, finger.RoiRadius > 0 ? finger.RoiRadius : FingerDetector.RoiRadius / 2);
            }
            else
            {
                HandMark.Visibility = Visibility.Collapsed;
                DepthRoi.Visibility = Visibility.Collapsed;
            }

            bool mouseOn = ControlMouse.IsChecked == true;
            bool reliable = finger.HandFound && !finger.BlindZone;
            int stableFingers = SmoothFingerCount(reliable ? finger.Count : 0, finger.Confidence);

            if (haveAnchor)
            {
                UpdateCursorFromAnchor(anchor, _ctxShoulderSk, _activeSide < 0, nowSeconds, nowMs);
                RecordCursor(nowMs, _smoothX, _smoothY, stableFingers);
            }

            if (reliable && haveAnchor)
                UpdateZHistory(anchor.Z, nowMs);

            bool tap = reliable && _foundStreak >= 4 && _cursorHistory.Count > 0 && DetectTap();
            string clickLabel = "—";

            if (tap && finger.Confidence >= 0.55)
            {
                // Posição e nº de dedos de ~220 ms ANTES do empurrão (o empurrão em si
                // desloca a mão e o cursor sairia do alvo).
                CursorSample pre = PreTapSample(nowMs);
                bool rightClick = pre.Fingers == 2;
                if (pre.Fingers == 1 || pre.Fingers == 2)
                {
                    if (RegisterClick(rightClick, mouseOn, pre.X, pre.Y, nowMs))
                    {
                        clickLabel = rightClick ? "direito" : "esquerdo";
                        if (!mouseOn) clickLabel += " (simulado)";
                        _freezeCursorUntilMs = nowMs + FreezeAfterClickMilliseconds;
                    }
                }
            }

            string fingersText = !reliable || stableFingers == 0 ? "?" : stableFingers.ToString();
            string sideText = _activeSide < 0 ? "esquerda" : "direita";
            GestureText.Text = string.Format(
                "Mão {0} | dedos ~{1} | picos {2} | confiança {3:0}% | região {4}px | Z {5:0.00} m | track {6} | {7}",
                sideText, fingersText, finger.Peaks, finger.Confidence * 100.0,
                finger.ValidPixels, haveAnchor ? anchor.Z : 0.0,
                predictedAnchor ? "pred" : (finger.HandFound ? "lock" : "—"),
                string.IsNullOrEmpty(finger.Reason) ? "—" : finger.Reason);

            string lockText = finger.BlindZone
                ? "mão na zona cega (<0,8 m): afaste ~20 cm para voltar a ver os dedos"
                : (finger.HandFound
                    ? "lock confirmado"
                    : (predictedAnchor ? "lock curto / previsão" : "procurando mão"));
            StatusText.Text = (mouseOn
                ? "Rastreando. Controle do mouse está LIGADO. "
                : "Rastreando. Controle do mouse está desligado. ")
                + lockText + " · mão " + sideText
                + (_skeletonLostFramesCtx > 0 ? " · skeleton instável (usando último ombro)" : "") + ".";

            if (clickLabel != "—")
                StatusText.Text += " Clique: " + clickLabel + ".";
        }

        private void ProcessAiTracking(double nowMs, double nowSeconds)
        {
            TryRestartHandAi(nowMs);
            if (_aiClient == null || !_aiClient.IsRunning)
            {
                _aiSelectedHand = null;
                _aiCurrentDepthSnapshot = null;
                ResetAiDepthHold();
                _aiPushSignalAvailable = false;
                ResetContactGestureState();
                HideAiOverlay();
                UpdateMaskPreview(null);
                ControlMouse.IsChecked = false;
                string detail = !String.IsNullOrWhiteSpace(_aiRestartError)
                    ? _aiRestartError
                    : (_aiClient == null ? "Execute INSTALAR-IA.bat na raiz do projeto." : _aiClient.LastError);
                AiSetupText.Text = "IA MediaPipe indisponível. " + detail;
                StatusText.Text = "Rastreamento pausado: a IA não está ativa; o detector depth não será usado para evitar alvos fantasmas.";
                GestureText.Text = "Instale a IA e reabra o Arco. O mouse fica desligado por segurança.";
                return;
            }

            AiHandFrame frame = _aiClient.Latest;
            if (frame == null)
            {
                ResetContactGestureState();
                AiSetupText.Text = "IA MediaPipe inicializando…";
                StatusText.Text = "Aguardando o primeiro resultado da IA. Se demorar mais de 20 s, confira Python/MediaPipe.";
                GestureText.Text = "Sem landmarks ainda · controle do mouse desligado recomendado.";
                HideAiOverlay();
                UpdateMaskPreview(null);
                return;
            }

            // Count the age from the frame's submission, not just the time stdout returned.
            double ageMs = (Stopwatch.GetTimestamp() - frame.SubmittedTimestamp) * 1000.0 / Stopwatch.Frequency;
            if (ageMs < 0.0) ageMs = 0.0;
            bool landmarksFreshForControl = ageMs <= 250.0;
            UpdatePerformanceText(ageMs, frame.InferenceMilliseconds, frame.UsedZoomFallback, frame.FrameId);
            if (ageMs > 420.0)
            {
                // Freeze the last OS cursor position and disable gestures instead of moving toward
                // stale landmarks. Keep the overlay briefly to avoid a sudden visual blink, but
                // expire the selected track if no fresh result arrives.
                ResetAiDepthHold();
                _aiPushSignalAvailable = false;
                _aiFoundStreak = 0;
                ResetAiTapState();
                ResetContactGestureState();
                if (ageMs > 750.0)
                {
                    _aiSelectedHand = null;
                    _aiCurrentDepthSnapshot = null;
                    _aiStableFingerCount = 0;
                    _fingerHistory.Clear();
                    _aiIndexTipHistory.Clear();
                    HideAiOverlay();
                    UpdateMaskPreview(null);
                }
                if (nowMs - _aiLastSeenMs > 700.0)
                {
                    _aiLockedSide = 0;
                    _aiAssociationHand = null;
                }
                AiSetupText.Text = "IA ativa, aguardando resultado recente; confira carga de CPU/Python.";
                StatusText.Text = "Resultado atrasado (" + ageMs.ToString("0", CultureInfo.InvariantCulture) +
                    " ms). Cursor mantido parado e cliques suspensos até chegar uma nova inferência.";
                GestureText.Text = ageMs > 750.0
                    ? "Rastreamento expirado · procurando novos landmarks."
                    : "Rastreamento pausado temporariamente · cursor mantido.";
                return;
            }

            bool newResult = frame.FrameId != _lastAiProcessedFrameId;
            if (newResult)
            {
                _lastAiProcessedFrameId = frame.FrameId;
                _aiRestartAttempts = 0; // first valid response confirms that the sidecar is healthy
                _aiNextRestartMs = 0.0;
                int side;
                AiTrackedHand chosen = ChooseAiHand(frame, nowMs, out side);
                if (chosen == null)
                {
                    _aiSelectedHand = null;
                    _aiCurrentDepthSnapshot = null;
                    ResetAiDepthHold();
                    _aiPushSignalAvailable = false;
                    _aiSelectedSide = 0;
                    _aiFoundStreak = 0;
                    _aiStableFingerCount = 0;
                    _aiLastVGesture = false;
                    _fingerHistory.Clear();
                    ResetAiTapState();
                    ResetContactGestureState();
                    _aiIndexTipHistory.Clear();
                    HideAiOverlay();
                    UpdateMaskPreview(null);
                    if (nowMs - _aiLastSeenMs > 700.0)
                    {
                        _aiLockedSide = 0;
                        _aiAssociationHand = null;
                    }
                    StatusText.Text = "IA ativa; nenhuma mão-alvo confirmada na RGB. Fundo/estante não são usados como fallback.";
                    GestureText.Text = String.IsNullOrEmpty(_aiLastRejectReason)
                        ? "Mão não detectada · aproxime a mão da câmera RGB sem sair do quadro."
                        : _aiLastRejectReason;
                    return;
                }

                // The sidecar can return a refined/recovered hand from an earlier RGB frame. Pair its
                // landmarks with that source frame's depth snapshot, not the current response frame.
                _aiCurrentDepthSnapshot = FindAiDepthSnapshot(chosen.SourceFrameId);
                if (_aiCurrentDepthSnapshot == null || !_aiCurrentDepthSnapshot.IsValid)
                    _aiCurrentDepthSnapshot = null;

                double landmarkAgeMs = ageMs;
                if (chosen.SourceSubmittedTimestamp > 0)
                {
                    landmarkAgeMs = (Stopwatch.GetTimestamp() - chosen.SourceSubmittedTimestamp) * 1000.0 / Stopwatch.Frequency;
                    if (landmarkAgeMs < 0.0) landmarkAgeMs = ageMs;
                }
                else if (chosen.SourceFrameId != frame.FrameId)
                {
                    // Never disguise an unknown cached-source timestamp as a fresh result.
                    landmarkAgeMs = Double.PositiveInfinity;
                }
                double effectiveAgeMs = Math.Max(ageMs, landmarkAgeMs);
                UpdatePerformanceText(effectiveAgeMs, frame.InferenceMilliseconds, frame.UsedZoomFallback, frame.FrameId);

                // A stale cached crop must not trigger gestures or drive the cursor as if it were new.
                if (landmarkAgeMs > 420.0)
                {
                    _aiSelectedHand = null;
                    _aiCurrentDepthSnapshot = null;
                    ResetAiDepthHold();
                    _aiPushSignalAvailable = false;
                    ResetContactGestureState();
                    _aiFoundStreak = 0;
                    _aiStableFingerCount = 0;
                    _fingerHistory.Clear();
                    ResetAiTapState();
                    _aiIndexTipHistory.Clear();
                    HideAiOverlay();
                    UpdateMaskPreview(null);
                    StatusText.Text = "Landmarks de recuperação antigos descartados; aguardando uma mão atualizada.";
                    GestureText.Text = "Resultado de mão atrasado · sem clique por segurança.";
                    return;
                }
                landmarksFreshForControl = ageMs <= 250.0 && landmarkAgeMs <= 250.0;

                if (_aiSelectedSide != 0 && side != _aiSelectedSide)
                {
                    ResetAiDepthHold();
                    ResetContactGestureState();
                }
                _aiSelectedHand = chosen;
                _aiAssociationHand = chosen;
                _aiSelectedSide = side;
                _aiLastSeenMs = nowMs;
                _aiFoundStreak++;
                AiHandGesture gesture = HandLandmarkMath.Classify(chosen);
                _aiLastVGesture = gesture.VGesture;
                // MediaPipe Hands Solutions exposes a handedness-label score, not a hand-detection score.
                // A valid 21-point landmark set gets a fixed vote weight; temporal voting stabilizes the gesture.
                _aiStableFingerCount = SmoothFingerCount(gesture.Count, 0.85);

                if (landmarksFreshForControl)
                {
                    UpdateCursorFromAi(chosen, nowSeconds, nowMs);
                    RecordCursor(nowMs, _smoothX, _smoothY, _aiStableFingerCount);
                }
                else
                {
                    // Keep the native cursor at its last position while cached landmarks age out.
                    _aiPushSignalAvailable = false;
                    ResetAiTapState();
                    ResetContactGestureState();
                    _aiIndexTipHistory.Clear();
                }

                int clickMode = ClickModeBox == null ? 0 : ClickModeBox.SelectedIndex;
                bool allowContactClicks = clickMode == 0 || clickMode == 2;
                bool allowAirTapClicks = clickMode == 1 || clickMode == 2;

                if (landmarksFreshForControl)
                    RecordIndexTipObservation(chosen, nowMs);
                else
                    _aiIndexTipHistory.Clear();

                // The pointer and calibration depend on the index-tip landmark and its stability,
                // not on a successful classification of the other four fingers.
                if (allowContactClicks && landmarksFreshForControl && _calibrationWindow == null)
                    ProcessFingerContactClick(chosen, nowMs, ControlMouse.IsChecked == true);
                else
                    ResetContactGestureState();

                if (!allowAirTapClicks)
                {
                    ResetAiTapState();
                    _aiPushSignalAvailable = false;
                    _aiLastPushUsedDepth = false;
                }
                else
                {
                    double pushSignal = 0.0;
                    bool usedDepth = false;
                    int currentClickGestureType = gesture.VGesture ? 2 : (gesture.IndexOnly ? 1 : 0);
                    if (currentClickGestureType != 0)
                    {
                        // Changing from index to V (or vice versa) begins a new intentional gesture.
                        // A one-frame drop to an unclassified pose does not erase the tap history.
                        if (_aiLastClickGestureType != 0 && currentClickGestureType != _aiLastClickGestureType)
                            ResetAiTapState();
                        _aiLastClickGestureType = currentClickGestureType;
                        _aiLastClickGestureMs = nowMs;
                    }
                    bool recentGestureGrace = _aiLastClickGestureType != 0 &&
                        nowMs - _aiLastClickGestureMs <= AiClickGestureGraceMilliseconds;
                    bool clickGesture = currentClickGestureType != 0 || recentGestureGrace;
                    bool hasPush = landmarksFreshForControl &&
                        TryGetAiPushSignal(chosen, _aiCurrentDepthSnapshot, out pushSignal, out usedDepth);

                    _aiPushSignalAvailable = hasPush;
                    if (!hasPush)
                    {
                        _aiTapHistory.Clear();
                        _aiTapLatched = false;
                        _aiReleaseFrames = 0;
                        _aiTapLatchedUsedDepth = false;
                    }
                    bool tap = _calibrationWindow == null && hasPush && clickGesture && landmarksFreshForControl &&
                               UpdateAiTapSignal(pushSignal, nowMs, usedDepth);
                    if (!landmarksFreshForControl)
                        ResetAiTapState();
                    if (tap)
                    {
                        _aiPendingTap = true;
                        _aiPendingTapMs = nowMs;
                        _aiPendingTapType = _aiLastClickGestureType;
                    }
                    if (!clickGesture)
                        ResetAiTapState();
                    else if (_aiPendingTap &&
                             (nowMs - _aiPendingTapMs > AiClickGestureGraceMilliseconds ||
                              _aiPendingTapType != _aiLastClickGestureType))
                    {
                        _aiPendingTap = false;
                    }
                    _aiLastPushUsedDepth = hasPush && usedDepth;

                    bool stableClickGesture =
                        (currentClickGestureType == _aiLastClickGestureType &&
                         ((_aiLastClickGestureType == 1 && _aiStableFingerCount == 1) ||
                          (_aiLastClickGestureType == 2 && _aiStableFingerCount == 2))) ||
                        (currentClickGestureType == 0 && recentGestureGrace && _aiLastClickGestureType != 0);
                    if (_aiPendingTap && stableClickGesture && _aiFoundStreak >= 3)
                    {
                        bool mouseOn = ControlMouse.IsChecked == true;
                        bool rightClick = _aiPendingTapType == 2;
                        _aiPendingTap = false;
                        double clickX = _smoothX;
                        double clickY = _smoothY;
                        if (_cursorHistory.Count > 0)
                        {
                            CursorSample preTap = PreTapSample(nowMs);
                            clickX = preTap.X;
                            clickY = preTap.Y;
                        }
                        if (RegisterClick(rightClick, mouseOn, clickX, clickY, nowMs))
                        {
                            _freezeCursorUntilMs = nowMs + FreezeAfterClickMilliseconds;
                            _aiLastClickLabel = (rightClick ? "Air Tap direito" : "Air Tap esquerdo") + (mouseOn ? " executado" : " simulado");
                            _aiLastClickMs = nowMs;
                        }
                    }
                }

                if (landmarksFreshForControl)
                {
                    DrawAiOverlay(chosen);
                    UpdateMaskPreview(HandLandmarkMath.BuildDebugMask(chosen, FingerDetector.DebugSize));
                }
                else
                {
                    HideAiOverlay();
                    UpdateMaskPreview(null);
                }
            }
            else if (_aiSelectedHand != null)
            {
                // Reuse the last target only while its source landmarks remain fresh enough.
                double selectedLandmarkAgeMs = ageMs;
                if (_aiSelectedHand.SourceSubmittedTimestamp > 0)
                    selectedLandmarkAgeMs = (Stopwatch.GetTimestamp() - _aiSelectedHand.SourceSubmittedTimestamp) * 1000.0 / Stopwatch.Frequency;
                if (selectedLandmarkAgeMs <= 250.0)
                {
                    landmarksFreshForControl = true;
                    UpdateCursorFromAi(_aiSelectedHand, nowSeconds, nowMs);
                    RecordCursor(nowMs, _smoothX, _smoothY, _aiStableFingerCount);
                    DrawAiOverlay(_aiSelectedHand);
                    UpdateMaskPreview(HandLandmarkMath.BuildDebugMask(_aiSelectedHand, FingerDetector.DebugSize));
                }
                else
                {
                    landmarksFreshForControl = false;
                    _aiPushSignalAvailable = false;
                    ResetAiTapState();
                    ResetContactGestureState();
                    _aiIndexTipHistory.Clear();
                    HideAiOverlay();
                    UpdateMaskPreview(null);
                    if (selectedLandmarkAgeMs > 420.0)
                    {
                        _aiSelectedHand = null;
                        _aiCurrentDepthSnapshot = null;
                        ResetAiDepthHold();
                        ResetContactGestureState();
                    }
                }
            }

            if (_aiSelectedHand == null)
            {
                AiSetupText.Text = "IA MediaPipe ativa · aguardando mão";
                return;
            }

            AiTrackedHand active = _aiSelectedHand;
            HandLandmark palm = HandLandmarkMath.PalmCenter(active);
            double palmDepth;
            bool hasDepth = TryGetDepthAtColorPoint(_aiCurrentDepthSnapshot, palm.X, palm.Y, out palmDepth);
            Skeleton body = SelectStableAiSkeleton(_skeletons);
            string sideName = _aiSelectedSide > 0 ? "direita" : "esquerda";
            string zText = hasDepth ? (palmDepth / 1000.0).ToString("0.00") + " m" : "inválido (RGB)";
            string vText = _aiLastVGesture ? "sim" : "não";
            AiSetupText.Text = "IA MediaPipe ativa · 21 landmarks · complexidade " +
                (_aiModelComplexity >= 0 ? _aiModelComplexity.ToString(CultureInfo.InvariantCulture) : "?") +
                " / zoom " + (_aiZoomModelComplexity == -2 ? "off" :
                    (_aiZoomModelComplexity >= 0 ? _aiZoomModelComplexity.ToString(CultureInfo.InvariantCulture) : "?"));
            StatusText.Text = "Mão alvo " + sideName + " rastreada por RGB; depth da palma: " + zText +
                              "; skeleton: " + (body == null ? "indisponível (fallback RGB)" : "pessoa encontrada") +
                              "; controle do mouse " + (ControlMouse.IsChecked == true ? "ligado" : "desligado") + ".";
            if (!String.IsNullOrEmpty(_aiLastClickLabel) && nowMs - _aiLastClickMs < 800.0)
                StatusText.Text += " Último toque: clique " + _aiLastClickLabel + ".";
            GestureText.Text = string.Format(CultureInfo.InvariantCulture,
                "Mão {0} | dedos ~{1} | V: {2} | certeza do rótulo de lado {3:0}% | palma ({4:0.00}, {5:0.00}) | Z {6} | toque atual: {7}",
                sideName, _aiStableFingerCount, vText, active.HandednessScore * 100.0, palm.X, palm.Y, zText,
                !_aiPushSignalAvailable ? "depth indisponível" : (_aiPushSignalHeld ? "depth retido (120 ms máx.)" : "depth métrico"));
            if (!landmarksFreshForControl)
            {
                StatusText.Text += " Landmarks atrasados: cursor mantido e cliques suspensos.";
                GestureText.Text = "Landmarks atrasados · aguardando inferência recente.";
            }
            else if (ClickModeBox != null && (ClickModeBox.SelectedIndex == 0 || ClickModeBox.SelectedIndex == 2))
            {
                GestureText.Text += " · contato: " + _contactGestureStatus;
            }
        }

        private static bool IsUsableAiHand(AiTrackedHand hand)
        {
            if (hand == null || hand.Points == null || hand.Points.Length != 21)
                return false;

            // MediaPipe predicts all 21 points even when some fingers are occluded. For cursor
            // tracking, validate the wrist/index chain first instead of rejecting the whole hand
            // because another predicted fingertip drifts outside the image.
            for (int i = 0; i < hand.Points.Length; i++)
            {
                HandLandmark point = hand.Points[i];
                if (Double.IsNaN(point.X) || Double.IsNaN(point.Y) || Double.IsNaN(point.Z) ||
                    Double.IsInfinity(point.X) || Double.IsInfinity(point.Y) || Double.IsInfinity(point.Z))
                    return false;
            }

            int[] cursorAnchors = { 0, 5, 6, 7, 8 };
            foreach (int i in cursorAnchors)
            {
                HandLandmark p = hand.Points[i];
                if (p.X < -0.20 || p.X > 1.20 || p.Y < -0.20 || p.Y > 1.20)
                    return false;
            }

            HandLandmark mcp = hand.Points[5];
            HandLandmark tip = hand.Points[8];
            double dx = tip.X - mcp.X;
            double dy = (tip.Y - mcp.Y) * (480.0 / 640.0);
            double dz = tip.Z - mcp.Z;
            double indexExtent3D = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            return indexExtent3D >= 0.012 &&
                   hand.HandednessScore >= 0.0 && hand.HandednessScore <= 1.0;
        }

        private AiTrackedHand ChooseAiHand(AiHandFrame frame, double nowMs, out int chosenSide)
        {
            chosenSide = 0;
            _aiLastRejectReason = "";
            if (frame == null || frame.Hands == null || frame.Hands.Count == 0)
            {
                _aiLastRejectReason = "MediaPipe não encontrou uma mão no RGB neste frame.";
                if (nowMs - _aiLastSeenMs > 700.0)
                {
                    _aiLockedSide = 0;
                    _aiAssociationHand = null;
                }
                return null;
            }

            List<AiTrackedHand> candidates = frame.Hands.FindAll(IsUsableAiHand);
            if (candidates.Count == 0)
            {
                _aiLastRejectReason = "Landmarks inválidos/degenerados; mantenha a palma e o indicador dentro do quadro RGB.";
                if (nowMs - _aiLastSeenMs > 700.0)
                {
                    _aiLockedSide = 0;
                    _aiAssociationHand = null;
                }
                return null;
            }

            int mode = HandModeBox.SelectedIndex;
            int requestedSide = mode == 0 ? 1 : (mode == 1 ? -1 : 0);
            if (mode == 2 && _aiLockedSide != 0)
            {
                List<AiTrackedHand> locked = candidates.FindAll(h => MapAiSide(h.RawLabel) == _aiLockedSide || MapAiSide(h.RawLabel) == 0);
                if (locked.Count > 0)
                {
                    AiTrackedHand picked = ClosestAiHand(locked);
                    chosenSide = _aiLockedSide;
                    _aiLockedSide = chosenSide;
                    return picked;
                }

                // Handedness classification can flicker when the palm rotates. If a candidate
                // remains spatially close to the previous landmarks, keep the physical track
                // even when MediaPipe briefly flips Left/Right.
                if (_aiAssociationHand != null && nowMs - _aiLastSeenMs <= 700.0)
                {
                    AiTrackedHand nearest = ClosestAiHand(candidates);
                    if (PalmDistanceNormalized(nearest, _aiAssociationHand) <= 0.22)
                    {
                        chosenSide = _aiLockedSide;
                        return nearest;
                    }
                }
                if (nowMs - _aiLastSeenMs <= 700.0)
                    return null; // hold the side lock; never jump to the other hand on a single bad frame
                _aiLockedSide = 0;
                _aiAssociationHand = null;
            }

            if (requestedSide != 0)
            {
                if (candidates.Count == 1)
                {
                    // In fixed-side mode the user explicitly chose which physical hand to present.
                    // A single contradictory label is not enough to drop the only candidate.
                    chosenSide = requestedSide;
                    return candidates[0];
                }

                // Prioritize geometric continuity over a single-frame label flip. A target-side
                // change through the UI clears this association, so this cannot cross-contaminate
                // a deliberate right/left selection change.
                if (_aiAssociationHand != null && nowMs - _aiLastSeenMs <= 700.0)
                {
                    AiTrackedHand nearest = ClosestAiHand(candidates);
                    if (PalmDistanceNormalized(nearest, _aiAssociationHand) <= 0.22)
                    {
                        chosenSide = requestedSide;
                        return nearest;
                    }
                }

                List<AiTrackedHand> match = candidates.FindAll(h => MapAiSide(h.RawLabel) == requestedSide || MapAiSide(h.RawLabel) == 0);
                if (match.Count == 0)
                {
                    _aiLastRejectReason = "A IA detectou uma mão, mas o rótulo de lado não bate. Confira 'Corrigir lados' ou mantenha a mão escolhida parada por um instante.";
                    return null;
                }
                AiTrackedHand picked = ClosestAiHand(match);
                chosenSide = requestedSide;
                return picked;
            }

            AiTrackedHand best = ClosestAiHand(candidates);
            chosenSide = MapAiSide(best.RawLabel);
            if (chosenSide == 0)
                chosenSide = HandLandmarkMath.PalmCenter(best).X < 0.5 ? 1 : -1;
            _aiLockedSide = chosenSide;
            return best;
        }

        private static double PalmDistanceNormalized(AiTrackedHand a, AiTrackedHand b)
        {
            if (a == null || b == null) return Double.MaxValue;
            HandLandmark pa = HandLandmarkMath.PalmCenter(a);
            HandLandmark pb = HandLandmarkMath.PalmCenter(b);
            double dx = pa.X - pb.X, dy = pa.Y - pb.Y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private AiTrackedHand ClosestAiHand(List<AiTrackedHand> candidates)
        {
            AiTrackedHand previous = _aiAssociationHand ?? _aiSelectedHand;
            if (candidates.Count == 1 || previous == null)
            {
                AiTrackedHand best = candidates[0];
                for (int i = 1; i < candidates.Count; i++)
                    if (candidates[i].HandednessScore > best.HandednessScore) best = candidates[i];
                return best;
            }

            HandLandmark oldPalm = HandLandmarkMath.PalmCenter(previous);
            AiTrackedHand closest = candidates[0];
            double bestCost = Double.MaxValue;
            foreach (AiTrackedHand c in candidates)
            {
                HandLandmark p = HandLandmarkMath.PalmCenter(c);
                double dx = p.X - oldPalm.X, dy = p.Y - oldPalm.Y;
                double cost = Math.Sqrt(dx * dx + dy * dy) - c.HandednessScore * 0.015;
                if (cost < bestCost) { bestCost = cost; closest = c; }
            }
            return closest;
        }

        private int MapAiSide(string rawLabel)
        {
            bool swap = SwapAiHandsBox.IsChecked == true;
            if (String.Equals(rawLabel, "Unknown", StringComparison.OrdinalIgnoreCase)) return 0;
            if (String.Equals(rawLabel, "Left", StringComparison.OrdinalIgnoreCase)) return swap ? 1 : -1;
            if (String.Equals(rawLabel, "Right", StringComparison.OrdinalIgnoreCase)) return swap ? -1 : 1;
            return 0;
        }

        private void UpdateCursorFromAi(AiTrackedHand hand, double nowSeconds, double nowMs)
        {
            // Arco v13.4 prototype: pointer is the index fingertip, not the palm center.
            // When calibrated, the 9-point homography learns the camera/screen orientation and perspective.
            HandLandmark tip = hand.Points[8];
            double nx, ny;
            Point mapped;
            if (_screenCalibration != null && _screenCalibration.TryMap(tip.X, tip.Y, out mapped))
            {
                nx = mapped.X;
                ny = mapped.Y;
            }
            else
            {
                // Diagnostic fallback only, prior to screen calibration.
                double x = InvertCursorXBox.IsChecked == true ? 1.0 - tip.X : tip.X;
                nx = Normalize(x, 0.04, 0.96);
                ny = Normalize(tip.Y, 0.04, 0.96);
            }
            _smoothX = Math.Max(0.0, Math.Min(1.0, _cursorXFilter.Filter(nx, nowSeconds)));
            _smoothY = Math.Max(0.0, Math.Min(1.0, _cursorYFilter.Filter(ny, nowSeconds)));
            PointerStatusText.Text = string.Format(CultureInfo.InvariantCulture,
                "Ponta do indicador: RGB ({0:0.000}, {1:0.000}) · cursor alvo ({2:0}%, {3:0}%) · {4}",
                tip.X, tip.Y, _smoothX * 100.0, _smoothY * 100.0,
                (_screenCalibration != null && _screenCalibration.IsCalibrated) ? "calibração 9 pontos" : "modo linear provisório; calibre a TV");
            if (ControlMouse.IsChecked == true && nowMs >= _freezeCursorUntilMs)
                MouseController.MoveNormalized(_smoothX, _smoothY);
        }

        private void UpdateInputFps(double nowMs)
        {
            _framesInFpsWindow++;
            if (_fpsWindowStartMs <= 0.0)
            {
                _fpsWindowStartMs = nowMs;
                return;
            }
            double elapsed = nowMs - _fpsWindowStartMs;
            if (elapsed >= 1000.0)
            {
                _inputFps = _framesInFpsWindow * 1000.0 / elapsed;
                _framesInFpsWindow = 0;
                _fpsWindowStartMs = nowMs;
            }
        }

        private void UpdatePerformanceText(double pipelineAgeMs, double inferenceMs, bool zoomFallback, int frameId)
        {
            if (PerformanceText == null) return;

            // Only one sample per actual Python result. ProcessAiTracking runs on every Kinect
            // frame, so repeatedly sampling Latest would bias the average toward old results.
            if (frameId != _aiLastPerformanceFrameId)
            {
                _aiLastPerformanceFrameId = frameId;
                if (!Double.IsNaN(inferenceMs) && !Double.IsInfinity(inferenceMs) && inferenceMs >= 0.0)
                {
                    _aiRecentInferenceMs.Enqueue(inferenceMs);
                    while (_aiRecentInferenceMs.Count > 10) _aiRecentInferenceMs.Dequeue();
                    if (_aiRecentInferenceMs.Count >= 5)
                    {
                        double average = 0.0;
                        foreach (double sample in _aiRecentInferenceMs) average += sample;
                        average /= _aiRecentInferenceMs.Count;
                        int desiredStride = (int)Math.Ceiling(average / 33.0);
                        desiredStride = Math.Max(1, Math.Min(6, desiredStride));
                        _aiStride = desiredStride;
                    }
                }
            }

            if (_aiClient != null)
            {
                _aiModelComplexity = _aiClient.ModelComplexity;
                _aiZoomModelComplexity = _aiClient.ZoomModelComplexity;
            }
            string primaryComplexity = _aiModelComplexity >= 0
                ? _aiModelComplexity.ToString(CultureInfo.InvariantCulture) : "?";
            string zoomComplexity = _aiZoomModelComplexity == -2 ? "off" :
                (_aiZoomModelComplexity >= 0
                    ? _aiZoomModelComplexity.ToString(CultureInfo.InvariantCulture) : "?");
            PerformanceText.Text = string.Format(CultureInfo.InvariantCulture,
                "Entrada {0:0.0} FPS · IA {1:0.0} ms · atraso {2:0} ms · stride {3} · modelo {4}/{5} · zoom {6}",
                _inputFps, inferenceMs, pipelineAgeMs, _aiStride, primaryComplexity, zoomComplexity,
                zoomFallback ? "sim" : "não");
        }

        private void UpdateCalibrationLivePreview()
        {
            ScreenCalibrationWindow window = _calibrationWindow;
            if (window == null || !window.IsVisible) return;

            AiTrackedHand hand = _aiSelectedHand;
            double tipAgeMs = _clock.Elapsed.TotalMilliseconds - _aiLastSeenMs;
            if (_aiSelectedHand != null && _aiSelectedHand.SourceSubmittedTimestamp > 0)
            {
                tipAgeMs = (Stopwatch.GetTimestamp() - _aiSelectedHand.SourceSubmittedTimestamp) * 1000.0 / Stopwatch.Frequency;
            }
            if (tipAgeMs > 350.0) hand = null; // do not display a cached landmark as a live pointer
            bool hasPointer = hand != null && hand.Points != null && hand.Points.Length >= 21;
            Point projected = new Point(0.5, 0.5);
            bool canCapture = false;
            string liveStatus;
            if (!hasPointer)
            {
                liveStatus = UseAiBox.IsChecked == true
                    ? "Mão não detectada. Mantenha o indicador e o pulso visíveis no quadro RGB."
                    : "Ative a IA MediaPipe para calibrar a ponta do indicador.";
            }
            else
            {
                HandLandmark tip = hand.Points[8];
                // While calibration is in progress, show a provisional direct RGB projection.
                // This lets the user see where the finger is being interpreted before a map exists.
                double x = InvertCursorXBox.IsChecked == true ? 1.0 - tip.X : tip.X;
                // Direct RGB-to-screen provisional mapping makes the live dot intuitive at the nine visual targets.
                // The final projective mapping is fitted from the nine measured point pairs.
                projected = new Point(Math.Max(0.0, Math.Min(1.0, x)), Math.Max(0.0, Math.Min(1.0, tip.Y)));
                string stabilityReason;
                Point averagedTip;
                canCapture = TryGetStableIndexTip(out averagedTip, out stabilityReason);
                liveStatus = canCapture
                    ? "MÃO DETECTADA · indicador estável · ENTER para capturar"
                    : stabilityReason;

                if (!_isCalibratingScreen && _screenCalibration != null && _screenCalibration.IsCalibrated)
                {
                    Point calibrated;
                    if (_screenCalibration.TryMap(tip.X, tip.Y, out calibrated))
                        projected = calibrated;
                }
            }

            window.UpdateLiveTracking(_colorBitmap, hand, liveStatus, canCapture, projected, hasPointer);
        }

        private void RecordIndexTipObservation(AiTrackedHand hand, double nowMs)
        {
            if (hand == null || hand.Points == null || hand.Points.Length < 21)
            {
                _aiIndexTipHistory.Clear();
                return;
            }
            HandLandmark tip = hand.Points[8];
            if (Double.IsNaN(tip.X) || Double.IsNaN(tip.Y) || Double.IsInfinity(tip.X) || Double.IsInfinity(tip.Y) ||
                tip.X < -0.20 || tip.X > 1.20 || tip.Y < -0.20 || tip.Y > 1.20)
            {
                _aiIndexTipHistory.Clear();
                return;
            }
            // Deliberately do not gate this history on IndexOnly: the four non-index fingers may
            // be occluded or misclassified while the index-tip landmark remains trackable.
            _aiIndexTipHistory.Enqueue(new IndexTipObservation { TimeMs = nowMs, X = tip.X, Y = tip.Y });
            while (_aiIndexTipHistory.Count > 8 || (_aiIndexTipHistory.Count > 0 && nowMs - _aiIndexTipHistory.Peek().TimeMs > 650.0))
                _aiIndexTipHistory.Dequeue();
        }

        private bool TryGetStableIndexTip(out Point point, out string reason)
        {
            point = new Point(0.5, 0.5);
            reason = "Mantenha a ponta do indicador visível e estável.";
            if (_aiSelectedHand == null || _aiSelectedHand.Points == null || _aiSelectedHand.Points.Length < 21)
            {
                reason = "A IA ainda não detectou a mão escolhida.";
                return false;
            }
            // Calibration is based on tip stability only. It should not fail merely because
            // MediaPipe misclassifies hidden middle/ring/pinky fingers.
            if (_aiIndexTipHistory.Count < 4)
            {
                reason = "Aguardando 4–6 frames estáveis da ponta do indicador…";
                return false;
            }
            IndexTipObservation[] all = _aiIndexTipHistory.ToArray();
            double now = _clock.Elapsed.TotalMilliseconds;
            if (now - all[all.Length - 1].TimeMs > 300.0)
            {
                reason = "Landmarks antigos. Aguarde a IA atualizar e tente novamente.";
                return false;
            }
            int start = Math.Max(0, all.Length - 6);
            double sx = 0.0, sy = 0.0;
            int count = 0;
            for (int i = start; i < all.Length; i++)
            {
                if (now - all[i].TimeMs > 500.0) continue;
                sx += all[i].X; sy += all[i].Y; count++;
            }
            if (count < 4)
            {
                reason = "Mantenha a ponta do indicador visível e estável por meio segundo.";
                return false;
            }
            sx /= count; sy /= count;
            double maxRadius = 0.0;
            for (int i = start; i < all.Length; i++)
            {
                if (now - all[i].TimeMs > 500.0) continue;
                double dx = all[i].X - sx, dy = all[i].Y - sy;
                maxRadius = Math.Max(maxRadius, Math.Sqrt(dx * dx + dy * dy));
            }
            if (maxRadius > 0.022)
            {
                reason = "A ponta ainda está tremendo (" + (maxRadius * 640.0).ToString("0") + " px). Segure-a estável.";
                return false;
            }
            point = new Point(sx, sy);
            reason = "Ponta estável; captura permitida.";
            return true;
        }

        private string GetScreenCalibrationPath()
        {
            return System.IO.Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "Arco", "screen-calibration-v1.txt");
        }

        private void CalibrateScreen_Click(object sender, RoutedEventArgs e)
        {
            ControlMouse.IsChecked = false;
            if (UseAiBox.IsChecked != true)
            {
                CalibrationStatusText.Text = "Ative 'Usar IA de mão MediaPipe' antes de iniciar a calibração.";
                return;
            }
            _calibrationSourcePoints.Clear();
            _calibrationTargetPoints.Clear();
            _aiIndexTipHistory.Clear();
            ResetAiDepthHold();
            _aiPushSignalAvailable = false;
            ResetAiTapState();
            ResetContactGestureState();
            if (_calibrationWindow != null)
            {
                try { _calibrationWindow.Close(); } catch (InvalidOperationException) { }
                _calibrationWindow = null;
            }
            _isCalibratingScreen = true;
            _calibrationWindow = new ScreenCalibrationWindow();
            _calibrationWindow.CaptureRequested += CalibrationWindow_CaptureRequested;
            _calibrationWindow.CancelRequested += CalibrationWindow_CancelRequested;
            _calibrationWindow.RestartRequested += CalibrationWindow_RestartRequested;
            _calibrationWindow.Closed += CalibrationWindow_Closed;
            _calibrationWindow.SetTarget(0, "TV em Duplicar (Win+P). Use a prévia RGB e os landmarks; o anel laranja é a posição que o Arco interpreta. Aponte ao alvo, espere o estado verde e pressione ENTER.");
            _calibrationWindow.Show();
            _calibrationWindow.Activate();
            UpdateCalibrationLivePreview();
            CalibrationStatusText.Text = "Calibração iniciada: 0/9 pontos. Controle do mouse desligado.";
        }

        private void CalibrationWindow_CaptureRequested(object sender, EventArgs e)
        {
            if (_calibrationWindow == null) return;
            Point source;
            string reason;
            if (!TryGetStableIndexTip(out source, out reason))
            {
                _calibrationWindow.SetMessage(reason + "  Pressione ENTER novamente quando estiver estável.");
                CalibrationStatusText.Text = "Captura não feita: " + reason;
                return;
            }

            int targetIndex = _calibrationSourcePoints.Count;
            _calibrationSourcePoints.Add(source);
            _calibrationTargetPoints.Add(ScreenCalibrationModel.GetScreenTarget(targetIndex));
            targetIndex++;
            CalibrationStatusText.Text = "Capturado " + targetIndex + "/" + ScreenCalibrationModel.TargetCount +
                " · ponta RGB (" + source.X.ToString("0.000") + ", " + source.Y.ToString("0.000") + ").";

            if (targetIndex < ScreenCalibrationModel.TargetCount)
            {
                _aiIndexTipHistory.Clear();
                _calibrationWindow.SetTarget(targetIndex,
                    "Ponto " + (targetIndex + 1) + "/" + ScreenCalibrationModel.TargetCount +
                    ": confira o anel provisório, estabilize o indicador até o estado verde e pressione ENTER.");
                return;
            }

            string fitError;
            if (!_screenCalibration.TryFit(_calibrationSourcePoints, _calibrationTargetPoints, out fitError))
            {
                _calibrationSourcePoints.Clear();
                _calibrationTargetPoints.Clear();
                _aiIndexTipHistory.Clear();
                _calibrationWindow.SetTarget(0, "Não foi possível ajustar os pontos: " + fitError + " Recomece pelo primeiro alvo.");
                CalibrationStatusText.Text = "Calibração não concluída: " + fitError;
                return;
            }

            string saveError;
            bool saved = _screenCalibration.Save(GetScreenCalibrationPath(), out saveError);
            _isCalibratingScreen = false;
            if (saved)
            {
                CalibrationStatusText.Text = "Calibração salva · erro médio " + (_screenCalibration.RmsError * 100.0).ToString("0.0") +
                    "% da tela. Refaça caso mova o Kinect, a TV ou a resolução.";
                _calibrationWindow.ShowCompleted(_screenCalibration.RmsError, _screenCalibration.PointErrors, true);
            }
            else
            {
                CalibrationStatusText.Text = "Calibração ativa apenas nesta sessão; falha ao salvar: " + saveError;
                _calibrationWindow.ShowCompleted(_screenCalibration.RmsError, _screenCalibration.PointErrors, false);
            }
            _calibrationSourcePoints.Clear();
            _calibrationTargetPoints.Clear();
        }

        private void CalibrationWindow_CancelRequested(object sender, EventArgs e)
        {
            _isCalibratingScreen = false;
            CalibrationStatusText.Text = "Calibração cancelada. A calibração anterior, se existente, foi mantida.";
            _calibrationSourcePoints.Clear();
            _calibrationTargetPoints.Clear();
        }

        private void CalibrationWindow_RestartRequested(object sender, EventArgs e)
        {
            _calibrationSourcePoints.Clear();
            _calibrationTargetPoints.Clear();
            _aiIndexTipHistory.Clear();
            if (_calibrationWindow != null)
                _calibrationWindow.SetTarget(0, "Reiniciada. Confira a prévia RGB e o anel provisório; pressione ENTER quando o indicador estiver estável (estado verde).");
            CalibrationStatusText.Text = "Calibração reiniciada: 0/9 pontos.";
        }

        private void CalibrationWindow_Closed(object sender, EventArgs e)
        {
            _isCalibratingScreen = false;
            if (Object.ReferenceEquals(sender, _calibrationWindow)) _calibrationWindow = null;
        }

        private void ClearCalibration_Click(object sender, RoutedEventArgs e)
        {
            if (_calibrationWindow != null)
            {
                try { _calibrationWindow.Close(); } catch (InvalidOperationException) { }
                _calibrationWindow = null;
            }
            _screenCalibration.Clear();
            _calibrationSourcePoints.Clear();
            _calibrationTargetPoints.Clear();
            _aiIndexTipHistory.Clear();
            try
            {
                if (File.Exists(GetScreenCalibrationPath())) File.Delete(GetScreenCalibrationPath());
                CalibrationStatusText.Text = "Calibração apagada. O cursor voltou ao mapeamento linear provisório.";
            }
            catch (Exception ex)
            {
                CalibrationStatusText.Text = "Calibração apagada da memória; não foi possível excluir o arquivo: " + ex.Message;
            }
        }

        private bool TryGetAiPushSignal(AiTrackedHand hand, AiDepthSnapshot depthSnapshot, out double signal, out bool usedDepth)
        {
            signal = 0.0;
            usedDepth = false;
            _aiPushSignalHeld = false;
            if (hand == null || hand.Points == null || hand.Points.Length < 21)
                return false;

            HandLandmark indexTip = hand.Points[8];
            double nowMs = _clock.Elapsed.TotalMilliseconds;
            double tipDepthMm;
            if (TryGetDepthAtColorPoint(depthSnapshot, indexTip.X, indexTip.Y, out tipDepthMm))
            {
                // Metric absolute depth: moving toward the Kinect decreases mm, so -depth rises.
                _aiLastValidTipDepthMm = tipDepthMm;
                _aiLastValidTipDepthMs = nowMs;
                _aiLastValidTipX = indexTip.X;
                _aiLastValidTipY = indexTip.Y;
                signal = -tipDepthMm / 1000.0;
                usedDepth = true;
                return true;
            }

            // Keep one fresh sample briefly if Depth drops out, but only while the landmark
            // remains close to the position where that sample was measured. This is a bounded
            // continuity aid, not a synthetic new depth measurement.
            double ageMs = nowMs - _aiLastValidTipDepthMs;
            if (ageMs >= 0.0 && ageMs <= AiDepthHoldMilliseconds &&
                !Double.IsNaN(_aiLastValidTipX) && !Double.IsNaN(_aiLastValidTipY))
            {
                double dx = indexTip.X - _aiLastValidTipX;
                double dy = (indexTip.Y - _aiLastValidTipY) * (480.0 / 640.0);
                double drift = Math.Sqrt(dx * dx + dy * dy);
                if (drift <= AiDepthHoldMaxDrift)
                {
                    signal = -_aiLastValidTipDepthMm / 1000.0;
                    usedDepth = true;
                    _aiPushSignalHeld = true;
                    return true;
                }
            }

            // No valid metric signal: invalidate the cached sample so a later return to an
            // old screen position cannot accidentally reuse stale depth from a previous pose.
            ResetAiDepthHold();
            return false;
        }

        private void ResetAiDepthHold()
        {
            _aiPushSignalHeld = false;
            _aiLastValidTipDepthMm = 0.0;
            _aiLastValidTipDepthMs = Double.NegativeInfinity;
            _aiLastValidTipX = Double.NaN;
            _aiLastValidTipY = Double.NaN;
        }

        private void CaptureAiDepthSnapshot(int frameId)
        {
            if (_aiDepthSnapshots == null || _aiDepthSnapshots.Length == 0) return;
            AiDepthSnapshot snapshot = _aiDepthSnapshots[_aiDepthSnapshotWrite % _aiDepthSnapshots.Length];
            _aiDepthSnapshotWrite++;
            snapshot.Capture(frameId, _colorToDepthIndex, _depthPixels, _colorToDepthLookupValid);
        }

        private AiDepthSnapshot FindAiDepthSnapshot(int frameId)
        {
            if (_aiDepthSnapshots == null) return null;
            for (int i = 0; i < _aiDepthSnapshots.Length; i++)
            {
                AiDepthSnapshot candidate = _aiDepthSnapshots[i];
                if (candidate != null && candidate.FrameId == frameId && candidate.IsValid)
                    return candidate;
            }
            return null;
        }

        private void UpdateColorToDepthLookup()
        {
            _colorToDepthLookupValid = false;
            if (_sensor == null || _depthPixels == null || _depthToColorPoints == null || _colorToDepthIndex == null)
                return;

            // -1 means no depth pixel projects to this RGB pixel.
            for (int i = 0; i < _colorToDepthIndex.Length; i++)
                _colorToDepthIndex[i] = -1;

            try
            {
                _sensor.CoordinateMapper.MapDepthFrameToColorFrame(
                    _sensor.DepthStream.Format,
                    _depthPixels,
                    _sensor.ColorStream.Format,
                    _depthToColorPoints);

                // Several depth pixels can project to one RGB pixel near occlusion edges.
                // Keep the closest valid surface so foreground fingers are preferred.
                for (int i = 0; i < _depthPixels.Length; i++)
                {
                    int d = _depthPixels[i].Depth;
                    if (d < DepthTemporalBuffer.MinMm || d > DepthTemporalBuffer.MaxMm)
                        continue;

                    ColorImagePoint cp = _depthToColorPoints[i];
                    if (cp.X < 0 || cp.X >= 640 || cp.Y < 0 || cp.Y >= 480)
                        continue;

                    int ci = cp.Y * 640 + cp.X;
                    int previous = _colorToDepthIndex[ci];
                    if (previous < 0 || d < _depthPixels[previous].Depth)
                        _colorToDepthIndex[ci] = i;
                }

                _colorToDepthLookupValid = true;
            }
            catch (Exception ex)
            {
                _colorToDepthLookupValid = false;
                Trace.WriteLine("Arco: falha ao mapear depth para RGB: " + ex.Message);
            }
        }

        private bool TryGetDepthAtColorPoint(AiDepthSnapshot snapshot, double normalizedX, double normalizedY, out double depthMm)
        {
            depthMm = 0.0;
            if (snapshot == null || !snapshot.IsValid ||
                normalizedX < 0.0 || normalizedX > 1.0 || normalizedY < 0.0 || normalizedY > 1.0)
                return false;

            int colorX = Math.Max(0, Math.Min(639, (int)Math.Round(normalizedX * 639.0)));
            int colorY = Math.Max(0, Math.Min(479, (int)Math.Round(normalizedY * 479.0)));

            // Depth is half the RGB resolution. Search nearby RGB pixels for the nearest
            // valid mapped depth sample rather than calling a non-existent reverse SDK API.
            int bestIndex = -1;
            int bestDistanceSquared = Int32.MaxValue;
            int bestDepth = Int32.MaxValue;
            const int searchRadius = 8;
            for (int oy = -searchRadius; oy <= searchRadius; oy++)
            {
                int y = colorY + oy;
                if (y < 0 || y >= 480) continue;
                for (int ox = -searchRadius; ox <= searchRadius; ox++)
                {
                    int x = colorX + ox;
                    if (x < 0 || x >= 640) continue;
                    int index = snapshot.ColorToDepthIndex[y * 640 + x];
                    if (index < 0) continue;

                    int dx = ox, dy = oy;
                    int distanceSquared = dx * dx + dy * dy;
                    int d = snapshot.DepthMm[index];
                    if (distanceSquared < bestDistanceSquared ||
                        (distanceSquared == bestDistanceSquared && d < bestDepth))
                    {
                        bestIndex = index;
                        bestDistanceSquared = distanceSquared;
                        bestDepth = d;
                    }
                }
            }

            if (bestIndex < 0 || bestDepth < DepthTemporalBuffer.MinMm || bestDepth > DepthTemporalBuffer.MaxMm)
                return false;

            int centerX = bestIndex % 320;
            int centerY = bestIndex / 320;
            int[] samples = _depthSamplesScratch;
            int count = 0;
            for (int oy = -2; oy <= 2; oy++)
            {
                int y = centerY + oy;
                if (y < 0 || y >= 240) continue;
                for (int ox = -2; ox <= 2; ox++)
                {
                    int x = centerX + ox;
                    if (x < 0 || x >= 320) continue;
                    int d = snapshot.DepthMm[y * 320 + x];
                    // Do not mix the hand surface with a nearby background/depth edge.
                    if (d >= DepthTemporalBuffer.MinMm && d <= DepthTemporalBuffer.MaxMm &&
                        Math.Abs(d - bestDepth) <= 120)
                        samples[count++] = d;
                }
            }

            if (count >= 3)
            {
                Array.Sort(samples, 0, count);
                depthMm = samples[count / 2];
            }
            else
            {
                // The center projection itself is valid even if the local neighborhood is sparse.
                depthMm = bestDepth;
            }
            return true;
        }

        private void ProcessFingerContactClick(AiTrackedHand hand, double nowMs, bool mouseOn)
        {
            double pairRatio, tripleRatio;
            int candidate = HandLandmarkMath.ClassifyContactGesture(hand, out pairRatio, out tripleRatio);

            if (_contactLatchedType != 0)
            {
                // For a three-finger click, opening the ring finger alone must not cause a
                // second left click while index+middle remain together. Release only after the
                // index-middle contact has opened for consecutive fresh inference results.
                bool stillClosed = pairRatio <= ContactPairReleaseRatio ||
                    (_contactLatchedType == 2 && tripleRatio <= ContactTripleReleaseRatio);
                if (stillClosed)
                    _contactReleaseFrames = 0;
                else
                    _contactReleaseFrames++;

                _contactGestureStatus = _contactLatchedType == 2
                    ? "3 dedos agrupados · clique direito armado até separar indicador/médio"
                    : "indicador+médio juntos · clique esquerdo armado";

                if (_contactReleaseFrames >= ContactReleaseConfirmFrames)
                {
                    _contactLatchedType = 0;
                    _contactReleaseFrames = 0;
                    _contactCandidateType = 0;
                    _contactCandidateFrames = 0;
                    _contactCandidateSinceMs = 0.0;
                    _contactGestureStatus = "solto · pronto para novo clique";
                }
                return;
            }

            if (candidate == 0)
            {
                _contactCandidateType = 0;
                _contactCandidateFrames = 0;
                _contactCandidateSinceMs = 0.0;
                _contactGestureStatus = "aberto";
                return;
            }

            if (candidate == _contactCandidateType && nowMs - _contactCandidateSinceMs <= ContactCandidateTimeoutMs)
            {
                _contactCandidateFrames++;
            }
            else
            {
                _contactCandidateType = candidate;
                _contactCandidateFrames = 1;
                _contactCandidateSinceMs = nowMs;
            }

            _contactGestureStatus = candidate == 2
                ? "confirmando 3 pontas agrupadas"
                : "confirmando contato indicador+médio";
            if (_contactCandidateFrames < ContactConfirmFrames)
                return;

            // Latch before dispatch so one held contact produces one click only, even if the
            // click cooldown blocks the event or mouse control is switched during the gesture.
            _contactLatchedType = candidate;
            _contactReleaseFrames = 0;
            _contactGestureStatus = candidate == 2 ? "3 dedos agrupados detectados" : "indicador+médio detectados";
            bool rightClick = candidate == 2;
            if (RegisterClick(rightClick, mouseOn, _smoothX, _smoothY, nowMs))
            {
                _freezeCursorUntilMs = nowMs + FreezeAfterClickMilliseconds;
                _aiLastClickLabel = (rightClick ? "contato de 3 dedos / direito" : "contato indicador+médio / esquerdo") +
                                    (mouseOn ? " executado" : " simulado");
                _aiLastClickMs = nowMs;
            }
        }

        private void ResetContactGestureState()
        {
            _contactCandidateType = 0;
            _contactCandidateFrames = 0;
            _contactCandidateSinceMs = 0.0;
            _contactLatchedType = 0;
            _contactReleaseFrames = 0;
            _contactGestureStatus = "aberto";
        }

        private void ClickModeBox_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            if (!IsInitialized) return;
            ResetAiTapState();
            ResetContactGestureState();
            _aiLastClickLabel = "";
            if (GestureText != null)
                GestureText.Text = "Modo de clique alterado; afaste os dedos antes do próximo gesto.";
        }

        private void ResetAiTapState()
        {
            _aiTapHistory.Clear();
            _aiTapLatched = false;
            _aiReleaseFrames = 0;
            _aiTapLatchedUsedDepth = false;
            _aiTapBaseline = 0.0;
            _aiLastClickGestureType = 0;
            _aiLastClickGestureMs = Double.NegativeInfinity;
            _aiPendingTap = false;
            _aiPendingTapMs = 0.0;
            _aiPendingTapType = 0;
        }

        private bool UpdateAiTapSignal(double signal, double nowMs, bool usedDepth)
        {
            // The current Air Tap path accepts metric Depth only. A future optical gesture
            // must use a separate signal and state machine, not mix its units with millimetres.
            if (!usedDepth)
                return false;

            const double threshold = 0.030; // 30 mm starting point; must be tuned on real sensor data.

            if (_aiTapLatched && usedDepth != _aiTapLatchedUsedDepth)
            {
                _aiTapLatched = false;
                _aiReleaseFrames = 0;
                _aiTapHistory.Clear();
            }
            if (_aiTapLatched)
            {
                if (signal <= _aiTapBaseline + threshold * 0.25) _aiReleaseFrames++;
                else _aiReleaseFrames = 0;
                if (_aiReleaseFrames >= 2)
                {
                    _aiTapLatched = false;
                    _aiReleaseFrames = 0;
                    _aiTapHistory.Clear();
                }
                return false;
            }

            if (_aiTapHistory.Count > 0 && _aiTapHistory.Peek().UsedDepth != usedDepth)
                _aiTapHistory.Clear();
            _aiTapHistory.Enqueue(new AiTapSample { TimeMs = nowMs, Push = signal, UsedDepth = usedDepth });
            while (_aiTapHistory.Count > 0 && nowMs - _aiTapHistory.Peek().TimeMs > AiTapWindowMilliseconds)
                _aiTapHistory.Dequeue();
            if (_aiTapHistory.Count < 4) return false;

            AiTapSample first = _aiTapHistory.Peek();
            AiTapSample last = default(AiTapSample);
            double peak = Double.MinValue;
            double peakTime = first.TimeMs;
            foreach (AiTapSample sample in _aiTapHistory)
            {
                last = sample;
                if (sample.Push > peak) { peak = sample.Push; peakTime = sample.TimeMs; }
            }

            double rise = peak - first.Push;
            double retreat = peak - last.Push;
            double minRetreat = Math.Max(0.015, rise * 0.35);
            double riseDurationMs = peakTime - first.TimeMs;
            double retreatDurationMs = last.TimeMs - peakTime;

            if (rise >= threshold && riseDurationMs >= 30.0 &&
                retreat >= minRetreat && retreatDurationMs >= 45.0)
            {
                _aiTapLatched = true;
                _aiTapBaseline = first.Push;
                _aiTapLatchedUsedDepth = usedDepth;
                _aiReleaseFrames = 0;
                _aiTapHistory.Clear();
                return true;
            }
            return false;
        }

        private void DrawAiOverlay(AiTrackedHand hand)
        {
            if (hand == null || hand.Points == null || hand.Points.Length < 21)
            {
                HideAiOverlay();
                return;
            }
            double ow = Overlay.ActualWidth, oh = Overlay.ActualHeight;
            if (ow <= 1.0 || oh <= 1.0) return;
            double scale = Math.Min(ow / 640.0, oh / 480.0);
            double offX = (ow - 640.0 * scale) / 2.0;
            double offY = (oh - 480.0 * scale) / 2.0;
            Point[] pts = new Point[21];
            for (int i = 0; i < 21; i++)
            {
                HandLandmark p = hand.Points[i];
                pts[i] = new Point(offX + p.X * 640.0 * scale, offY + p.Y * 480.0 * scale);
            }
            for (int i = 0; i < _aiConnectionLines.Count; i++)
            {
                int a = HandLandmarkMath.Connections[i, 0], b = HandLandmarkMath.Connections[i, 1];
                Line line = _aiConnectionLines[i];
                line.X1 = pts[a].X; line.Y1 = pts[a].Y;
                line.X2 = pts[b].X; line.Y2 = pts[b].Y;
                line.Visibility = Visibility.Visible;
            }
            for (int i = 0; i < _aiLandmarkDots.Count; i++)
            {
                Ellipse dot = _aiLandmarkDots[i];
                Canvas.SetLeft(dot, pts[i].X - dot.Width / 2.0);
                Canvas.SetTop(dot, pts[i].Y - dot.Height / 2.0);
                dot.Visibility = Visibility.Visible;
            }
            HandLandmark palm = HandLandmarkMath.PalmCenter(hand);
            Canvas.SetLeft(HandMark, offX + palm.X * 640.0 * scale - HandMark.Width / 2.0);
            Canvas.SetTop(HandMark, offY + palm.Y * 480.0 * scale - HandMark.Height / 2.0);
            HandMark.Visibility = Visibility.Visible;
            HandLandmark indexTip = hand.Points[8];
            double tipX = offX + indexTip.X * 640.0 * scale;
            double tipY = offY + indexTip.Y * 480.0 * scale;
            Canvas.SetLeft(IndexTipMark, tipX - IndexTipMark.Width / 2.0);
            Canvas.SetTop(IndexTipMark, tipY - IndexTipMark.Height / 2.0);
            IndexTipMark.Visibility = Visibility.Visible;
            DepthRoi.Visibility = Visibility.Collapsed;
        }

        private void HideAiOverlay()
        {
            foreach (Line line in _aiConnectionLines) line.Visibility = Visibility.Collapsed;
            foreach (Ellipse dot in _aiLandmarkDots) dot.Visibility = Visibility.Collapsed;
            HandMark.Visibility = Visibility.Collapsed;
            IndexTipMark.Visibility = Visibility.Collapsed;
            DepthRoi.Visibility = Visibility.Collapsed;
        }

        private Skeleton SelectStableAiSkeleton(Skeleton[] skeletons)
        {
            if (_aiLockedSkeletonId >= 0 && skeletons != null)
            {
                foreach (Skeleton s in skeletons)
                    if (s != null && s.TrackingState != SkeletonTrackingState.NotTracked &&
                        s.TrackingId == _aiLockedSkeletonId)
                        return s;
                _aiLockedSkeletonId = -1;
            }
            Skeleton best = SelectBestSkeleton(skeletons);
            if (best != null && best.TrackingId != 0)
                _aiLockedSkeletonId = best.TrackingId;
            return best;
        }

        private void SwapAiHandsBox_Click(object sender, RoutedEventArgs e)
        {
            _aiSelectedHand = null;
            _aiAssociationHand = null;
            _aiCurrentDepthSnapshot = null;
            ResetAiDepthHold();
            _aiPushSignalAvailable = false;
            _aiLockedSide = 0;
            _aiFoundStreak = 0;
            _lastAiProcessedFrameId = -1;
            ResetAiTapState();
            ResetGestureState();
        }

        private bool TryBuildArmContext(Skeleton s, out ArmContext ctx)
        {
            ctx = default(ArmContext);
            Joint sc = s.Joints[JointType.ShoulderCenter];
            SkeletonPoint shoulder;
            if (s.TrackingState == SkeletonTrackingState.Tracked &&
                sc.TrackingState != JointTrackingState.NotTracked)
            {
                shoulder = sc.Position;
            }
            else
            {
                // PositionOnly (usuário perto demais p/ joints): centro de massa ~ quadril.
                shoulder = s.Position;
                shoulder.Y += 0.28f;
            }

            if (shoulder.Z < 0.5f)
                return false;

            DepthImageFormat fmt = _sensor.DepthStream.Format;
            CoordinateMapper mapper = _sensor.CoordinateMapper;
            DepthImagePoint sp = mapper.MapSkeletonPointToDepthPoint(shoulder, fmt);
            ctx.ShoulderU = sp.X;
            ctx.ShoulderV = sp.Y;
            ctx.BodyZMm = (int)Math.Round(shoulder.Z * 1000.0);

            // Qual sentido do depth é a DIREITA do usuário (aprendido dos dois ombros).
            Joint sr = s.Joints[JointType.ShoulderRight];
            Joint sl = s.Joints[JointType.ShoulderLeft];
            if (s.TrackingState == SkeletonTrackingState.Tracked &&
                sr.TrackingState != JointTrackingState.NotTracked &&
                sl.TrackingState != JointTrackingState.NotTracked)
            {
                DepthImagePoint rp = mapper.MapSkeletonPointToDepthPoint(sr.Position, fmt);
                DepthImagePoint lp = mapper.MapSkeletonPointToDepthPoint(sl.Position, fmt);
                int dxp = rp.X - lp.X;
                if (Math.Abs(dxp) > 6)
                    _rightImgSign = dxp > 0 ? 1.0 : -1.0;
            }

            ctx.RightImageSign = _rightImgSign;
            _ctxShoulderSk = shoulder;
            return true;
        }

        private bool TryPalmAnchor(FingerAnalysis f, out SkeletonPoint p)
        {
            p = default(SkeletonPoint);
            if (f.HandDepthMm <= 0 || _depthTemporal == null)
                return false;

            DepthImagePoint dp = new DepthImagePoint
            {
                X = Math.Max(0, Math.Min(_depthTemporal.Width - 1, f.PalmX)),
                Y = Math.Max(0, Math.Min(_depthTemporal.Height - 1, f.PalmY)),
                Depth = f.HandDepthMm
            };
            p = _sensor.CoordinateMapper.MapDepthPointToSkeletonPoint(_sensor.DepthStream.Format, dp);
            return true;
        }

        /// <summary>
        /// Mão dentro da zona cega do sensor: usa a ponta visível do antebraço e prolonga ~11 cm
        /// na direção antebraço -> ponta (comprimento médio da palma).
        /// </summary>
        private bool TryBlindAnchor(FingerAnalysis f, out SkeletonPoint p)
        {
            p = default(SkeletonPoint);
            if (f.HandDepthMm <= 0 || _depthTemporal == null)
                return false;

            DepthImageFormat fmt = _sensor.DepthStream.Format;
            CoordinateMapper mapper = _sensor.CoordinateMapper;
            int w = _depthTemporal.Width, h = _depthTemporal.Height;

            SkeletonPoint tip = mapper.MapDepthPointToSkeletonPoint(fmt, new DepthImagePoint
            {
                X = Math.Max(0, Math.Min(w - 1, f.PalmX)),
                Y = Math.Max(0, Math.Min(h - 1, f.PalmY)),
                Depth = f.HandDepthMm
            });

            SkeletonPoint origin = _ctxShoulderSk;
            if (f.ForearmValid && f.ForearmDepthMm > 0)
            {
                origin = mapper.MapDepthPointToSkeletonPoint(fmt, new DepthImagePoint
                {
                    X = Math.Max(0, Math.Min(w - 1, f.ForearmX)),
                    Y = Math.Max(0, Math.Min(h - 1, f.ForearmY)),
                    Depth = f.ForearmDepthMm
                });
            }

            double vx = tip.X - origin.X, vy = tip.Y - origin.Y, vz = tip.Z - origin.Z;
            double len = Math.Sqrt(vx * vx + vy * vy + vz * vz);
            if (len < 0.01)
            {
                p = tip;
                return true;
            }

            const double extend = 0.11;
            p = new SkeletonPoint();
            p.X = (float)(tip.X + vx / len * extend);
            p.Y = (float)(tip.Y + vy / len * extend);
            p.Z = (float)(tip.Z + vz / len * extend);
            return true;
        }

        private void UpdateRightAxis(Skeleton s)
        {
            Joint r = s.Joints[JointType.ShoulderRight];
            Joint l = s.Joints[JointType.ShoulderLeft];
            if (r.TrackingState == JointTrackingState.NotTracked ||
                l.TrackingState == JointTrackingState.NotTracked)
                return;

            double dx = r.Position.X - l.Position.X;
            if (Math.Abs(dx) > 0.10)
                _rightAxisSign = dx > 0 ? 1.0 : -1.0;
        }

        private void RecordCursor(double nowMs, double x, double y, int fingers)
        {
            _cursorHistory.Add(new CursorSample { TimeMs = nowMs, X = x, Y = y, Fingers = fingers });
            while (_cursorHistory.Count > 0 && nowMs - _cursorHistory[0].TimeMs > 500.0)
                _cursorHistory.RemoveAt(0);
        }

        private CursorSample PreTapSample(double nowMs)
        {
            CursorSample best = _cursorHistory[_cursorHistory.Count - 1];
            double bestAge = -1.0;
            foreach (CursorSample c in _cursorHistory)
            {
                double age = nowMs - c.TimeMs;
                if (age >= PreTapLookbackMilliseconds && (bestAge < 0 || age < bestAge))
                {
                    best = c;
                    bestAge = age;
                }
            }

            if (bestAge < 0)
                best = _cursorHistory[0];   // histórico curto: usa o ponto mais antigo disponível
            return best;
        }

        private void UpdateMaskPreview(byte[] mask)
        {
            if (_maskBitmap == null) return;
            int size = FingerDetector.DebugSize;
            if (mask == null)
            {
                byte[] blank = new byte[size * size];
                _maskBitmap.WritePixels(new Int32Rect(0, 0, size, size), blank, size, 0);
                return;
            }
            _maskBitmap.WritePixels(new Int32Rect(0, 0, size, size), mask, size, 0);
        }

        private void UpdateCursorFromAnchor(SkeletonPoint anchor, SkeletonPoint shoulder, bool leftHand, double nowSeconds, double nowMs)
        {
            double side = leftHand ? -1.0 : 1.0;
            double xRel = (anchor.X - shoulder.X) * _rightAxisSign;
            double xCenter = side * AirOffsetX;
            double nx = Normalize(xRel, xCenter - AirWidth / 2.0, xCenter + AirWidth / 2.0);
            double yTop = shoulder.Y + AirOffsetY + AirHeight / 2.0;
            double ny = Normalize(yTop - anchor.Y, 0.0, AirHeight);
            _smoothX = Math.Max(0.0, Math.Min(1.0, _cursorXFilter.Filter(nx, nowSeconds)));
            _smoothY = Math.Max(0.0, Math.Min(1.0, _cursorYFilter.Filter(ny, nowSeconds)));
            if (ControlMouse.IsChecked == true && nowMs >= _freezeCursorUntilMs)
                MouseController.MoveNormalized(_smoothX, _smoothY);
        }

        private Skeleton SelectBestSkeleton(Skeleton[] skeletons)
        {
            Skeleton best = null;
            double bestScore = double.MinValue;
            foreach (Skeleton s in skeletons)
            {
                if (s == null || s.TrackingState == SkeletonTrackingState.NotTracked)
                    continue;

                // Tracked é preferido; PositionOnly (perto demais p/ joints) ainda dá o plano do tronco.
                double score = s.TrackingState == SkeletonTrackingState.Tracked ? 10.0 : 0.0;
                score += Math.Max(0.0, 3.0 - Math.Min(3.0, s.Position.Z)) * 0.5;
                if (score > bestScore)
                {
                    bestScore = score;
                    best = s;
                }
            }
            return best;
        }

        private int SelectedHandMode
        {
            get { return HandModeBox == null ? 0 : HandModeBox.SelectedIndex; }
        }

        private bool RegisterClick(bool right, bool mouseOn, double nx, double ny, double nowMs)
        {
            if (nowMs - _lastClickMs < ClickCooldownMilliseconds)
                return false;

            _lastClickMs = nowMs;
            if (!mouseOn)
                return true;     // só simula (o v9 clicava de verdade mesmo com o controle desligado)

            MouseController.MoveNormalized(nx, ny);
            if (right) MouseController.RightClick(); else MouseController.LeftClick();
            return true;
        }

        private int SmoothFingerCount(int current, double confidence)
        {
            if (confidence < 0.32)
                current = 0;

            _fingerHistory.Enqueue(new FingerSample
            {
                Count = Math.Max(0, Math.Min(5, current)),
                Confidence = Math.Max(0.0, Math.Min(1.0, confidence))
            });

            while (_fingerHistory.Count > 9)
                _fingerHistory.Dequeue();

            double[] votes = new double[6];
            foreach (FingerSample sample in _fingerHistory)
            {
                double w = 0.20 + 0.80 * sample.Confidence;
                votes[sample.Count] += w;
            }

            int best = 0;
            for (int c = 1; c <= 5; c++)
                if (votes[c] > votes[best])
                    best = c;

            double total = 0.0;
            for (int c = 0; c <= 5; c++)
                total += votes[c];

            if (best == 0 || total <= 0.0)
                return 0;

            // Histerese: uma mudança para 1/2 dedos precisa de apoio de ~50% do voto.
            if (votes[best] / total >= 0.48)
                return best;

            return 0;
        }

        private void UpdateZHistory(float z, double nowMs)
        {
            _zHistory.Enqueue(new ZSample { TimeMs = nowMs, Z = z });
            while (_zHistory.Count > 0 && nowMs - _zHistory.Peek().TimeMs > TapWindowMilliseconds)
                _zHistory.Dequeue();
        }

        private bool DetectTap()
        {
            if (_zHistory.Count < 4)
                return false;

            ZSample first = _zHistory.Peek();
            ZSample last = _zHistory.Last();

            double dt = last.TimeMs - first.TimeMs;
            if (dt < 60 || dt > TapWindowMilliseconds)
                return false;

            double minZ = first.Z;
            double minTimeMs = first.TimeMs;
            foreach (ZSample s in _zHistory)
            {
                if (s.Z < minZ)
                {
                    minZ = s.Z;
                    minTimeMs = s.TimeMs;
                }
            }

            // Z menor = mão foi em direção ao Kinect. Só esse sentido é um "toque".
            double advance = first.Z - minZ;
            double retreat = last.Z - minZ;

            // Exige um pequeno retorno depois do avanço para não transformar movimento
            // contínuo do cursor em clique repetido.
            return advance >= 0.040 &&
                   retreat >= 0.010 &&
                   (minTimeMs - first.TimeMs) >= 30;
        }

        private void DrawHandMark(SkeletonPoint hand)
        {
            ColorImagePoint p = _sensor.CoordinateMapper.MapSkeletonPointToColorPoint(hand, _sensor.ColorStream.Format);
            double ow = Overlay.ActualWidth;
            double oh = Overlay.ActualHeight;
            if (ow <= 1 || oh <= 1) return;

            double scale = Math.Min(ow / 640.0, oh / 480.0);
            double offX = (ow - 640.0 * scale) / 2.0;
            double offY = (oh - 480.0 * scale) / 2.0;

            Canvas.SetLeft(HandMark, offX + p.X * scale - HandMark.Width / 2.0);
            Canvas.SetTop(HandMark, offY + p.Y * scale - HandMark.Height / 2.0);
            HandMark.Visibility = Visibility.Visible;
        }

        private void DrawDepthRoi(SkeletonPoint hand, int roiRadius)
        {
            DepthImagePoint p = _sensor.CoordinateMapper.MapSkeletonPointToDepthPoint(hand, _sensor.DepthStream.Format);
            double ow = DepthOverlay.ActualWidth;
            double oh = DepthOverlay.ActualHeight;
            if (ow <= 1 || oh <= 1) return;

            double scale = Math.Min(ow / 320.0, oh / 240.0);
            double offX = (ow - 320.0 * scale) / 2.0;
            double offY = (oh - 240.0 * scale) / 2.0;
            double roi = roiRadius;

            Canvas.SetLeft(DepthRoi, offX + (p.X - roi) * scale);
            Canvas.SetTop(DepthRoi, offY + (p.Y - roi) * scale);
            DepthRoi.Width = roi * 2.0 * scale;
            DepthRoi.Height = roi * 2.0 * scale;
            DepthRoi.Visibility = Visibility.Visible;
        }

        private void ResetGestureState()
        {
            _zHistory.Clear();
            _fingerHistory.Clear();
            _cursorXFilter.Reset();
            _cursorYFilter.Reset();
            _smoothX = 0.5;
            _smoothY = 0.5;
            _cursorHistory.Clear();
            _handTrack.Reset();
            _hasPrevTip = false;
            _foundStreak = 0;
            _notFoundFrames = 0;
        }

        private void PaintDepth()
        {
            if (_depthTemporal == null)
                return;

            int[] filtered = _depthTemporal.Mm;
            for (int i = 0; i < filtered.Length; i++)
            {
                int d = filtered[i];
                byte v;

                if (d <= 0)
                {
                    v = 0;
                }
                else
                {
                    double t = (d - 650.0) / 3350.0;
                    t = Math.Max(0.0, Math.Min(1.0, t));
                    v = (byte)Math.Round(255.0 * (1.0 - t));
                }

                int o = i * 4;
                if (d <= 0)
                {
                    // depth desconhecido: <0,8 m, sombra de IR, sol ou além de 4 m
                    _depthColors[o] = 80;
                    _depthColors[o + 1] = 0;
                    _depthColors[o + 2] = 60;
                    _depthColors[o + 3] = 255;
                    continue;
                }

                _depthColors[o] = v;
                _depthColors[o + 1] = v;
                _depthColors[o + 2] = v;
                _depthColors[o + 3] = 255;
            }
        }

        private static double Distance3D(SkeletonPoint a, SkeletonPoint b)
        {
            double x = a.X - b.X, y = a.Y - b.Y, z = a.Z - b.Z;
            return Math.Sqrt(x * x + y * y + z * z);
        }

        private static double ReadEnvDouble(string name, double fallback)
        {
            string value = Environment.GetEnvironmentVariable(name);
            if (String.IsNullOrWhiteSpace(value)) return fallback;
            double parsed;
            if (!Double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out parsed) ||
                Double.IsNaN(parsed) || Double.IsInfinity(parsed))
                return fallback;
            return Math.Max(0.001, Math.Min(100.0, parsed));
        }

        private static double Normalize(double value, double min, double max)
        {
            if (max <= min) return 0.5;
            double t = (value - min) / (max - min);
            if (t < 0) return 0;
            if (t > 1) return 1;
            return t;
        }

        private void HandModeBox_SelectionChanged(object sender, System.Windows.Controls.SelectionChangedEventArgs e)
        {
            if (!IsInitialized) return;
            _lockedSide = 0;
            _aiLockedSide = 0;
            _aiSelectedHand = null;
            _aiAssociationHand = null;
            _aiCurrentDepthSnapshot = null;
            ResetAiDepthHold();
            _aiPushSignalAvailable = false;
            _aiFoundStreak = 0;
            ResetAiTapState();
            ResetContactGestureState();
            _aiLastClickLabel = "";
            _lastAiProcessedFrameId = -1;
            ResetGestureState();
            if (StatusText != null)
                StatusText.Text = "Mão alvo alterada. Estenda a mão escolhida à frente do corpo.";
        }

        private void SeatedBox_Click(object sender, RoutedEventArgs e)
        {
            if (_sensor == null) return;
            _sensor.SkeletonStream.TrackingMode = SeatedBox.IsChecked == true
                ? SkeletonTrackingMode.Seated : SkeletonTrackingMode.Default;
            ResetGestureState();
        }

        private void Window_KeyDown(object sender, KeyEventArgs e)
        {
            if (e.Key == Key.F8)
            {
                ControlMouse.IsChecked = !ControlMouse.IsChecked;
                e.Handled = true;
            }
        }

        private void UseAiBox_Click(object sender, RoutedEventArgs e)
        {
            _aiSelectedHand = null;
            _aiAssociationHand = null;
            _aiCurrentDepthSnapshot = null;
            ResetAiDepthHold();
            _aiPushSignalAvailable = false;
            _aiLockedSide = 0;
            _aiFoundStreak = 0;
            _lastAiProcessedFrameId = -1;
            ResetAiTapState();
            ResetContactGestureState();
            ResetGestureState();
            if (AiSetupText != null && UseAiBox.IsChecked == true && _aiClient == null)
                AiSetupText.Text = "IA não instalada. Execute tools\\ai\\install-ai.bat uma vez e reabra o programa.";
        }

        private void Window_Closing(object sender, System.ComponentModel.CancelEventArgs e)
        {
            if (_calibrationWindow != null)
            {
                try { _calibrationWindow.CaptureRequested -= CalibrationWindow_CaptureRequested; } catch (Exception ex) { Trace.WriteLine("Arco: erro removendo captura de calibração: " + ex.Message); }
                try { _calibrationWindow.Close(); } catch (Exception ex) { Trace.WriteLine("Arco: erro fechando janela de calibração: " + ex.Message); }
                _calibrationWindow = null;
            }
            lock (_framePacketGate)
            {
                _isClosing = true;
                if (_pendingFramePacket != null)
                {
                    _pendingFramePacket.InUse = false;
                    _pendingFramePacket = null;
                }
            }
            StopSensor();
        }

        private void StopSensor()
        {
            lock (_framePacketGate)
            {
                if (_pendingFramePacket != null)
                {
                    _pendingFramePacket.InUse = false;
                    _pendingFramePacket = null;
                }
            }
            KinectSensor sensor = _sensor;
            _sensor = null;
            if (sensor != null)
            {
                try { sensor.AllFramesReady -= Sensor_AllFramesReady; }
                catch (Exception ex) { Trace.WriteLine("Arco: falha ao remover handler do Kinect: " + ex.Message); }
                try { if (sensor.IsRunning) sensor.Stop(); }
                catch (Exception ex) { Trace.WriteLine("Arco: falha ao parar o Kinect: " + ex.Message); }
            }

            HandLandmarkClient client = _aiClient;
            _aiClient = null;
            _aiCurrentDepthSnapshot = null;
            if (client != null)
            {
                try { client.Dispose(); }
                catch (Exception ex) { Trace.WriteLine("Arco: falha ao encerrar o servidor MediaPipe: " + ex.Message); }
            }
        }
    }
}
