using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace KinectAirMouse
{
    public struct HandLandmark
    {
        public double X;
        public double Y;
        public double Z;

        public HandLandmark(double x, double y, double z)
        {
            X = x; Y = y; Z = z;
        }
    }

    public sealed class AiTrackedHand
    {
        public string RawLabel { get; set; }
        public double HandednessScore { get; set; }
        public HandLandmark[] Points { get; set; }
        // v17: cached crop refinements/recoveries retain the ID of their source RGB frame.
        public int SourceFrameId { get; set; }
        public long SourceSubmittedTimestamp { get; set; }
    }

    public sealed class AiHandFrame
    {
        public int FrameId { get; set; }
        public List<AiTrackedHand> Hands { get; set; }
        // Stopwatch.GetTimestamp() values are monotonic and comparable across process threads.
        public long ReceivedTimestamp { get; set; }
        public long SubmittedTimestamp { get; set; }
        public double InferenceMilliseconds { get; set; }
        public bool UsedZoomFallback { get; set; }
    }

    /// <summary>
    /// Persistent Python/MediaPipe sidecar. Frames are latest-only (no queue backlog):
    /// if inference is busy, a newer RGB frame replaces the pending one.
    /// </summary>
    public sealed class HandLandmarkClient : IDisposable
    {
        private readonly object _gate = new object();
        private readonly AutoResetEvent _wake = new AutoResetEvent(false);
        private readonly ManualResetEvent _ready = new ManualResetEvent(false);
        private Process _process;
        private Thread _worker;
        private byte[] _pendingPixels;
        // Spare buffer returned after the previous frame has been written to the pipe.
        // Together with the pending slot this avoids allocating a 1.2 MB LOH array per frame.
        private byte[] _sparePixels;
        private int _pendingFrameId;
        private long _pendingSubmittedTimestamp;
        // A bounded lookup lets the UI measure the age of asynchronous crop landmarks and
        // associate their depth snapshot with the exact source frame.
        private readonly Dictionary<int, long> _recentSubmittedTimestamps = new Dictionary<int, long>();
        private readonly Queue<int> _submittedFrameOrder = new Queue<int>();
        private const int SubmissionHistoryCapacity = 128;
        private const int ResponseTimeoutMilliseconds = 2500;
        private const int ReadyTimeoutMilliseconds = 15000;
        private AiHandFrame _latest;
        private volatile bool _stopping;
        private volatile bool _running;
        private readonly StringBuilder _tracebackBuffer = new StringBuilder();
        private bool _inTraceback;
        private string _lastError = "";
        private string _lastDiagnostic = "";
        private int _modelComplexity = -1;
        private int _zoomModelComplexity = -1;

        public bool IsRunning { get { return _running; } }
        public string LastError { get { lock (_gate) return _lastError; } }
        public string LastDiagnostic { get { lock (_gate) return _lastDiagnostic; } }
        public AiHandFrame Latest { get { lock (_gate) return _latest; } }
        public int ModelComplexity { get { lock (_gate) return _modelComplexity; } }
        public int ZoomModelComplexity { get { lock (_gate) return _zoomModelComplexity; } }

        public bool Start(string pythonPath, string scriptPath, out string error)
        {
            error = "";
            if (!File.Exists(pythonPath))
            {
                error = "Python do ambiente IA não encontrado: " + pythonPath;
                SetError(error);
                return false;
            }
            if (!File.Exists(scriptPath))
            {
                error = "Script MediaPipe não encontrado: " + scriptPath;
                SetError(error);
                return false;
            }

            try
            {
                ProcessStartInfo psi = new ProcessStartInfo();
                psi.FileName = pythonPath;
                psi.Arguments = "-u \"" + scriptPath + "\"";
                psi.WorkingDirectory = Path.GetDirectoryName(scriptPath);
                psi.UseShellExecute = false;
                psi.CreateNoWindow = true;
                psi.RedirectStandardInput = true;
                psi.RedirectStandardOutput = true;
                psi.RedirectStandardError = true;
                psi.StandardOutputEncoding = Encoding.UTF8;
                psi.StandardErrorEncoding = Encoding.UTF8;
                psi.EnvironmentVariables["PYTHONIOENCODING"] = "utf-8";
                _tracebackBuffer.Clear();
                _inTraceback = false;
                lock (_gate)
                {
                    _modelComplexity = -1;
                    _zoomModelComplexity = -1;
                    _lastDiagnostic = "";
                    _recentSubmittedTimestamps.Clear();
                    _submittedFrameOrder.Clear();
                    _latest = null;
                }

                _process = new Process();
                _process.StartInfo = psi;
                _process.EnableRaisingEvents = true;
                _process.ErrorDataReceived += delegate(object sender, DataReceivedEventArgs e)
                {
                    if (String.IsNullOrWhiteSpace(e.Data)) return;
                    string line = e.Data.TrimEnd();
                    if (line.StartsWith("READY ", StringComparison.Ordinal))
                    {
                        try { _ready.Set(); }
                        catch (ObjectDisposedException) { }
                        return;
                    }
                    if (line.StartsWith("AI_CONFIG:", StringComparison.Ordinal))
                    {
                        ParseAiConfig(line.Substring("AI_CONFIG:".Length));
                        return;
                    }

                    if (line.StartsWith("AI_START_ERROR", StringComparison.Ordinal) ||
                        line.StartsWith("Bad frame length", StringComparison.Ordinal) ||
                        line.StartsWith("Error:", StringComparison.OrdinalIgnoreCase))
                    {
                        SetError(line.Trim());
                        return;
                    }
                    if (line.StartsWith("AI_FRAME_ERROR", StringComparison.Ordinal) ||
                        line.StartsWith("AI_ZOOM_ERROR", StringComparison.Ordinal))
                    {
                        // Transient per-frame/worker failures are diagnostics, not proof that
                        // the whole sidecar died; do not let them mask a later exit reason.
                        lock (_gate) _lastDiagnostic = line.Trim();
                        Trace.WriteLine("Arco MediaPipe diagnóstico: " + line.Trim());
                        return;
                    }

                    // Keep the full Python traceback, including its final exception type/message.
                    // Routine MediaPipe/absl INFO and WARNING lines are not application errors.
                    if (line.StartsWith("Traceback", StringComparison.Ordinal))
                    {
                        _inTraceback = true;
                        _tracebackBuffer.Clear();
                        _tracebackBuffer.AppendLine(line);
                        return;
                    }
                    if (_inTraceback)
                    {
                        _tracebackBuffer.AppendLine(line);
                        bool exceptionLine = line.Length > 0 && !Char.IsWhiteSpace(line[0]);
                        if (exceptionLine)
                        {
                            SetError(_tracebackBuffer.ToString().Trim());
                            _tracebackBuffer.Clear();
                            _inTraceback = false;
                        }
                        return;
                    }
                    if (line.Contains("ModuleNotFoundError") || line.Contains("ImportError"))
                        SetError(line.Trim());
                };
                _process.Exited += delegate
                {
                    _running = false;
                    try { _ready.Set(); } // wake the worker if startup exited before the READY handshake
                    catch (ObjectDisposedException) { }
                    if (!_stopping)
                    {
                        string prior = LastError;
                        SetError(String.IsNullOrWhiteSpace(prior)
                            ? "O processo MediaPipe terminou. Execute INSTALAR-IA.bat e confira a instalação."
                            : "O processo MediaPipe terminou: " + prior);
                    }
                };
                // Publish running before Start so an immediate Exited event cannot be
                // overwritten by a later _running=true assignment.
                _running = true;
                if (!_process.Start())
                {
                    _running = false;
                    error = "Não foi possível iniciar o processo MediaPipe.";
                    SetError(error);
                    return false;
                }
                _process.BeginErrorReadLine();
                _worker = new Thread(WorkerLoop);
                _worker.IsBackground = true;
                _worker.Name = "Arco MediaPipe worker";
                _worker.Start();
                return true;
            }
            catch (Exception ex)
            {
                _running = false;
                error = ex.Message;
                SetError("Falha ao iniciar MediaPipe: " + ex.Message);
                // Start can fail after Process.Start succeeded (for example, while starting
                // the worker thread). Do not leave a Python sidecar running without a client.
                TerminateProcess();
                return false;
            }
        }

        public void SubmitFrame(byte[] pixels, int frameId)
        {
            if (!_running || pixels == null || pixels.Length != 640 * 480 * 4 || _stopping)
                return;

            lock (_gate)
            {
                if (_stopping || !_running)
                    return;

                // The pending slot is never read by the worker until it atomically takes it
                // under this same lock. It can therefore be overwritten by a newer frame.
                if (_pendingPixels == null)
                {
                    _pendingPixels = _sparePixels;
                    _sparePixels = null;
                    if (_pendingPixels == null)
                        _pendingPixels = new byte[pixels.Length];
                }
                Buffer.BlockCopy(pixels, 0, _pendingPixels, 0, pixels.Length);
                _pendingFrameId = frameId;
                long submittedTimestamp = Stopwatch.GetTimestamp();
                _pendingSubmittedTimestamp = submittedTimestamp;
                _recentSubmittedTimestamps[frameId] = submittedTimestamp;
                _submittedFrameOrder.Enqueue(frameId);
                while (_submittedFrameOrder.Count > SubmissionHistoryCapacity)
                {
                    int expiredId = _submittedFrameOrder.Dequeue();
                    _recentSubmittedTimestamps.Remove(expiredId);
                }
            }
            _wake.Set();
        }

        private void WorkerLoop()
        {
            try
            {
                // Do not send a 1.2 MB frame into stdin until Python has imported MediaPipe
                // and confirmed it is reading the protocol. This avoids an unbounded first Write.
                if (!_ready.WaitOne(ReadyTimeoutMilliseconds))
                {
                    _running = false;
                    SetError("Timeout aguardando o MediaPipe inicializar (" + ReadyTimeoutMilliseconds + " ms). Execute INSTALAR-IA.bat em uma janela aberta e confira a mensagem do pip.");
                    TerminateProcess();
                    return;
                }
                if (_stopping || !_running) return;

                Stream input = _process.StandardInput.BaseStream;
                StreamReader output = _process.StandardOutput;
                while (!_stopping && _running)
                {
                    _wake.WaitOne(250);
                    if (_stopping || !_running) break;

                    byte[] frame;
                    int frameId;
                    long submittedTimestamp;
                    lock (_gate)
                    {
                        frame = _pendingPixels;
                        frameId = _pendingFrameId;
                        submittedTimestamp = _pendingSubmittedTimestamp;
                        _pendingPixels = null;
                    }
                    if (frame == null) continue;

                    byte[] header = new byte[8];
                    Buffer.BlockCopy(BitConverter.GetBytes(frameId), 0, header, 0, 4);
                    Buffer.BlockCopy(BitConverter.GetBytes(frame.Length), 0, header, 4, 4);
                    try
                    {
                        input.Write(header, 0, header.Length);
                        input.Write(frame, 0, frame.Length);
                        input.Flush();
                    }
                    finally
                    {
                        // Write has consumed the bytes; the inference may continue using the
                        // bytes inside Python, but it no longer references this managed array.
                        ReturnFrameBuffer(frame);
                        frame = null;
                    }

                    // Do not block forever if Python stalls. On timeout the sidecar is stopped;
                    // MainWindow's watchdog will start a fresh process with bounded backoff.
                    Task<string> responseTask = output.ReadLineAsync();
                    if (!responseTask.Wait(ResponseTimeoutMilliseconds))
                    {
                        _running = false;
                        SetError("Timeout: MediaPipe não respondeu em " + ResponseTimeoutMilliseconds + " ms; reinício automático será tentado.");
                        TerminateProcess();
                        try { responseTask.Wait(500); }
                        catch (Exception ex) { Trace.WriteLine("Arco: leitura MediaPipe encerrou após timeout: " + ex.Message); }
                        break;
                    }

                    string line = responseTask.GetAwaiter().GetResult();
                    if (line == null)
                    {
                        _running = false;
                        SetError("MediaPipe encerrou sem devolver landmarks. " + LastError);
                        TerminateProcess();
                        break;
                    }

                    AiHandFrame parsed;
                    if (TryParse(line, out parsed))
                    {
                        parsed.ReceivedTimestamp = Stopwatch.GetTimestamp();
                        parsed.SubmittedTimestamp = submittedTimestamp;
                        lock (_gate)
                        {
                            foreach (AiTrackedHand hand in parsed.Hands)
                            {
                                long sourceTimestamp;
                                hand.SourceSubmittedTimestamp = _recentSubmittedTimestamps.TryGetValue(
                                    hand.SourceFrameId, out sourceTimestamp) ? sourceTimestamp : 0L;
                            }
                            _latest = parsed;
                        }
                    }
                    else
                    {
                        SetError("Resposta inválida do MediaPipe (frame " + frameId + ").");
                    }
                }
            }
            catch (Exception ex)
            {
                if (!_stopping)
                {
                    _running = false;
                    SetError("Falha no canal MediaPipe: " + ex.Message);
                    TerminateProcess();
                }
            }
        }

        private void ReturnFrameBuffer(byte[] pixels)
        {
            if (pixels == null || _stopping) return;
            lock (_gate)
            {
                if (!_stopping && _sparePixels == null &&
                    (_pendingPixels == null || !Object.ReferenceEquals(_pendingPixels, pixels)))
                    _sparePixels = pixels;
            }
        }

        private void TerminateProcess()
        {
            try
            {
                Process process = _process;
                if (process == null) return;
                try
                {
                    if (!process.HasExited)
                        process.Kill();
                }
                catch (InvalidOperationException) { }
                catch (System.ComponentModel.Win32Exception ex) { SetError("Não foi possível encerrar o processo MediaPipe: " + ex.Message); }
                try { process.WaitForExit(1000); }
                catch (InvalidOperationException) { }
            }
            catch (Exception ex)
            {
                SetError("Erro ao encerrar o processo MediaPipe: " + ex.Message);
            }
        }

        private static bool TryParse(string line, out AiHandFrame result)
        {
            result = null;
            try
            {
                string[] parts = line.Split(';');
                if (parts.Length < 4) return false;
                int frameId = Int32.Parse(parts[0], CultureInfo.InvariantCulture);
                int count = Int32.Parse(parts[1], CultureInfo.InvariantCulture);
                double inferenceMs = Double.Parse(parts[2], CultureInfo.InvariantCulture);
                int zoomFlag = Int32.Parse(parts[3], CultureInfo.InvariantCulture);
                bool v17Records = count > 0 && parts.Length == 4 + count * 66;
                bool legacyRecords = parts.Length == 4 + count * 65;
                if (frameId < 0 || count < 0 || count > 2 || (!v17Records && !legacyRecords) ||
                    Double.IsNaN(inferenceMs) || Double.IsInfinity(inferenceMs) || inferenceMs < 0.0 || inferenceMs > 60000.0 ||
                    (zoomFlag != 0 && zoomFlag != 1))
                    return false;

                AiHandFrame f = new AiHandFrame();
                f.FrameId = frameId;
                f.InferenceMilliseconds = inferenceMs;
                f.UsedZoomFallback = zoomFlag == 1;
                f.Hands = new List<AiTrackedHand>(count);
                int pos = 4;
                for (int h = 0; h < count; h++)
                {
                    AiTrackedHand hand = new AiTrackedHand();
                    if (v17Records)
                    {
                        hand.SourceFrameId = Int32.Parse(parts[pos++], CultureInfo.InvariantCulture);
                        if (hand.SourceFrameId < 0) return false;
                    }
                    else
                    {
                        hand.SourceFrameId = frameId;
                    }
                    hand.RawLabel = parts[pos++];
                    hand.HandednessScore = Double.Parse(parts[pos++], CultureInfo.InvariantCulture);
                    if (Double.IsNaN(hand.HandednessScore) || Double.IsInfinity(hand.HandednessScore) ||
                        hand.HandednessScore < 0.0 || hand.HandednessScore > 1.0)
                        return false;
                    hand.Points = new HandLandmark[21];
                    for (int i = 0; i < 21; i++)
                    {
                        double x = Double.Parse(parts[pos++], CultureInfo.InvariantCulture);
                        double y = Double.Parse(parts[pos++], CultureInfo.InvariantCulture);
                        double z = Double.Parse(parts[pos++], CultureInfo.InvariantCulture);
                        if (Double.IsNaN(x) || Double.IsInfinity(x) ||
                            Double.IsNaN(y) || Double.IsInfinity(y) ||
                            Double.IsNaN(z) || Double.IsInfinity(z))
                            return false;
                        hand.Points[i] = new HandLandmark(x, y, z);
                    }
                    f.Hands.Add(hand);
                }
                result = f;
                return true;
            }
            catch
            {
                return false;
            }
        }

        private void ParseAiConfig(string configuration)
        {
            int primary = -1;
            int zoom = -1;
            string[] fields = (configuration ?? "").Split(';');
            foreach (string field in fields)
            {
                int equals = field.IndexOf('=');
                if (equals <= 0) continue;
                string name = field.Substring(0, equals).Trim();
                string value = field.Substring(equals + 1).Trim();
                int parsed;
                if (String.Equals(name, "complexity", StringComparison.OrdinalIgnoreCase) &&
                    Int32.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out parsed) &&
                    (parsed == 0 || parsed == 1))
                    primary = parsed;
                else if (String.Equals(name, "zoom_complexity", StringComparison.OrdinalIgnoreCase))
                {
                    if (String.Equals(value, "disabled", StringComparison.OrdinalIgnoreCase))
                        zoom = -2;
                    else if (Int32.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out parsed) &&
                             (parsed == 0 || parsed == 1))
                        zoom = parsed;
                }
            }
            lock (_gate)
            {
                if (primary >= 0) _modelComplexity = primary;
                if (zoom == -2 || zoom >= 0) _zoomModelComplexity = zoom;
            }
        }

        private void SetError(string message)
        {
            lock (_gate) _lastError = message ?? "";
        }

        public void Dispose()
        {
            _stopping = true;
            _running = false;
            try { _wake.Set(); } catch (ObjectDisposedException) { }
            try { _ready.Set(); } catch (ObjectDisposedException) { }

            // Kill first so an outstanding ReadLineAsync/pipe write cannot keep the worker alive.
            TerminateProcess();
            Thread worker = _worker;
            if (worker != null && worker.IsAlive && worker != Thread.CurrentThread)
            {
                try { worker.Join(1800); }
                catch (ThreadStateException ex) { SetError("Erro aguardando worker MediaPipe: " + ex.Message); }
            }

            Process process = _process;
            _process = null;
            lock (_gate)
            {
                _pendingPixels = null;
                _sparePixels = null;
                _latest = null;
                _recentSubmittedTimestamps.Clear();
                _submittedFrameOrder.Clear();
            }
            if (process != null)
            {
                try { process.Dispose(); }
                catch (Exception ex) { SetError("Erro liberando processo MediaPipe: " + ex.Message); }
            }

            // Do not dispose the wait handle under a worker that did not exit in time.
            if (worker == null || !worker.IsAlive)
            {
                try { _wake.Dispose(); }
                catch (ObjectDisposedException) { }
                try { _ready.Dispose(); }
                catch (ObjectDisposedException) { }
            }
        }
    }
}
