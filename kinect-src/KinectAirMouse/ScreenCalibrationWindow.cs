using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;

namespace KinectAirMouse
{
    /// <summary>Fullscreen calibration with a live Kinect preview, 21 landmarks and a provisional cursor.</summary>
    internal sealed class ScreenCalibrationWindow : Window
    {
        private const double PreviewWidth = 280.0;
        private const double PreviewHeight = 210.0;
        private const double PreviewPanelWidth = 304.0;
        private const double PreviewPanelHeight = 310.0;

        private readonly Canvas _canvas;
        private readonly Ellipse _outer;
        private readonly Ellipse _inner;
        private readonly Line _crossH;
        private readonly Line _crossV;
        private readonly TextBlock _headline;
        private readonly TextBlock _status;
        private readonly TextBlock _footer;
        private readonly Ellipse _liveCursorOuter;
        private readonly Ellipse _liveCursorInner;
        private readonly TextBlock _liveCursorLabel;
        private readonly Border _previewPanel;
        private readonly Image _cameraPreview;
        private readonly Canvas _cameraOverlay;
        private readonly TextBlock _previewStatus;
        private readonly Line[] _landmarkLines = new Line[HandLandmarkMath.Connections.GetLength(0)];
        private readonly Ellipse[] _landmarkDots = new Ellipse[21];
        private int _targetIndex;
        private bool _complete;

        public event EventHandler CaptureRequested;
        public event EventHandler CancelRequested;
        public event EventHandler RestartRequested;

        public ScreenCalibrationWindow()
        {
            Title = "Arco — calibração da tela Final 1 experimental";
            WindowStyle = WindowStyle.None;
            ResizeMode = ResizeMode.NoResize;
            WindowState = WindowState.Maximized;
            Topmost = true;
            ShowInTaskbar = true;
            Background = new SolidColorBrush(Color.FromRgb(8, 10, 14));
            Foreground = Brushes.White;
            KeyDown += OnKeyDown;

            _canvas = new Canvas { ClipToBounds = true };
            Content = _canvas;
            _headline = new TextBlock
            {
                Text = "CALIBRAÇÃO DO ARCO",
                FontSize = 26,
                FontWeight = FontWeights.SemiBold,
                Foreground = Brushes.White,
                TextAlignment = TextAlignment.Center
            };
            _status = new TextBlock
            {
                Text = "Aponte a ponta do indicador para o alvo. Os outros dedos não precisam ser classificados perfeitamente; mantenha a ponta visível e estável.",
                FontSize = 16,
                Foreground = new SolidColorBrush(Color.FromRgb(190, 200, 214)),
                TextAlignment = TextAlignment.Center,
                TextWrapping = TextWrapping.Wrap,
                Width = 780
            };
            _footer = new TextBlock
            {
                Text = "ENTER / ESPAÇO = capturar quando estável   ·   R = reiniciar   ·   ESC = cancelar",
                FontSize = 15,
                Foreground = new SolidColorBrush(Color.FromRgb(150, 160, 174)),
                TextAlignment = TextAlignment.Center
            };

            _outer = new Ellipse { Width = 42, Height = 42, Stroke = Brush("#32DCBE"), StrokeThickness = 2.0 };
            _inner = new Ellipse { Width = 10, Height = 10, Fill = Brush("#FFB941") };
            _crossH = new Line { Stroke = Brush("#32DCBE"), StrokeThickness = 1.5 };
            _crossV = new Line { Stroke = Brush("#32DCBE"), StrokeThickness = 1.5 };
            _liveCursorOuter = new Ellipse { Width = 40, Height = 40, Stroke = Brush("#FFB941"), StrokeThickness = 3, Fill = Brush("#20FFB941"), Visibility = Visibility.Collapsed };
            _liveCursorInner = new Ellipse { Width = 8, Height = 8, Fill = Brush("#FFB941"), Visibility = Visibility.Collapsed };
            _liveCursorLabel = new TextBlock { Text = "PONTEIRO PROVISÓRIO", FontSize = 11, FontWeight = FontWeights.SemiBold, Foreground = Brush("#FFB941"), Background = Brush("#CC111417"), Padding = new Thickness(5, 2, 5, 2), Visibility = Visibility.Collapsed };

            _canvas.Children.Add(_headline);
            _canvas.Children.Add(_status);
            _canvas.Children.Add(_footer);
            _canvas.Children.Add(_crossH);
            _canvas.Children.Add(_crossV);
            _canvas.Children.Add(_outer);
            _canvas.Children.Add(_inner);
            _canvas.Children.Add(_liveCursorOuter);
            _canvas.Children.Add(_liveCursorInner);
            _canvas.Children.Add(_liveCursorLabel);

            // Live camera preview with all MediaPipe landmarks; the panel moves away from the active target.
            StackPanel previewStack = new StackPanel { Margin = new Thickness(8) };
            TextBlock previewTitle = new TextBlock
            {
                Text = "VISÃO DO KINECT · LANDMARKS",
                FontSize = 11,
                FontWeight = FontWeights.SemiBold,
                Foreground = Brushes.White
            };
            Grid imageGrid = new Grid { Width = PreviewWidth, Height = PreviewHeight, ClipToBounds = true };
            _cameraPreview = new Image { Stretch = Stretch.Fill };
            _cameraOverlay = new Canvas { Width = PreviewWidth, Height = PreviewHeight, ClipToBounds = true, IsHitTestVisible = false };
            imageGrid.Children.Add(_cameraPreview);
            imageGrid.Children.Add(_cameraOverlay);
            _previewStatus = new TextBlock
            {
                Text = "Aguardando a primeira mão…",
                Width = PreviewWidth,
                Height = 48,
                Margin = new Thickness(0, 5, 0, 0),
                TextWrapping = TextWrapping.Wrap,
                FontSize = 12,
                Foreground = Brush("#E3A44B")
            };
            previewStack.Children.Add(previewTitle);
            previewStack.Children.Add(imageGrid);
            previewStack.Children.Add(_previewStatus);
            _previewPanel = new Border
            {
                Width = PreviewPanelWidth,
                Height = PreviewPanelHeight,
                Background = Brush("#EE111519"),
                BorderBrush = Brush("#4A5965"),
                BorderThickness = new Thickness(1),
                CornerRadius = new CornerRadius(8),
                Child = previewStack,
                IsHitTestVisible = false
            };
            _canvas.Children.Add(_previewPanel);

            for (int i = 0; i < _landmarkLines.Length; i++)
            {
                _landmarkLines[i] = new Line { Stroke = Brush("#3BE3B0"), StrokeThickness = 1.6 };
                _cameraOverlay.Children.Add(_landmarkLines[i]);
            }
            for (int i = 0; i < _landmarkDots.Length; i++)
            {
                _landmarkDots[i] = new Ellipse { Width = 5, Height = 5, Fill = Brush("#D9FFE8") };
                _cameraOverlay.Children.Add(_landmarkDots[i]);
            }
            _landmarkDots[8].Width = 10;
            _landmarkDots[8].Height = 10;
            _landmarkDots[8].Fill = Brush("#FFB941");
            _landmarkDots[8].Stroke = Brushes.White;
            _landmarkDots[8].StrokeThickness = 1;

            SizeChanged += delegate { LayoutVisuals(); PlaceTarget(); PlacePreviewPanel(); };
            Loaded += delegate { LayoutVisuals(); PlaceTarget(); PlacePreviewPanel(); Focus(); };
            _targetIndex = 0;
        }

        public void SetTarget(int index, string message)
        {
            _complete = false;
            _targetIndex = Math.Max(0, Math.Min(ScreenCalibrationModel.TargetCount - 1, index));
            _headline.Text = "CALIBRAÇÃO · ALVO " + (_targetIndex + 1) + " / " + ScreenCalibrationModel.TargetCount;
            _status.Text = message ?? "Aponte a ponta do indicador para o alvo e mantenha-a visível e estável.";
            _outer.Visibility = Visibility.Visible;
            _inner.Visibility = Visibility.Visible;
            _crossH.Visibility = Visibility.Visible;
            _crossV.Visibility = Visibility.Visible;
            PlaceTarget();
            PlacePreviewPanel();
        }

        public void SetMessage(string message)
        {
            _status.Text = message ?? "";
        }

        public void UpdateLiveTracking(WriteableBitmap rgbFrame, AiTrackedHand hand, string state,
            bool readyToCapture, Point projectedPointer, bool hasProjectedPointer)
        {
            if (rgbFrame != null && !Object.ReferenceEquals(_cameraPreview.Source, rgbFrame))
                _cameraPreview.Source = rgbFrame;

            bool hasHand = hand != null && hand.Points != null && hand.Points.Length >= 21;
            for (int i = 0; i < _landmarkLines.Length; i++)
            {
                Line line = _landmarkLines[i];
                if (!hasHand)
                {
                    line.Visibility = Visibility.Collapsed;
                    continue;
                }
                int a = HandLandmarkMath.Connections[i, 0];
                int b = HandLandmarkMath.Connections[i, 1];
                HandLandmark pa = hand.Points[a], pb = hand.Points[b];
                line.X1 = Clamp01(pa.X) * PreviewWidth;
                line.Y1 = Clamp01(pa.Y) * PreviewHeight;
                line.X2 = Clamp01(pb.X) * PreviewWidth;
                line.Y2 = Clamp01(pb.Y) * PreviewHeight;
                line.Visibility = Visibility.Visible;
            }
            for (int i = 0; i < _landmarkDots.Length; i++)
            {
                Ellipse dot = _landmarkDots[i];
                if (!hasHand)
                {
                    dot.Visibility = Visibility.Collapsed;
                    continue;
                }
                HandLandmark p = hand.Points[i];
                Canvas.SetLeft(dot, Clamp01(p.X) * PreviewWidth - dot.Width / 2.0);
                Canvas.SetTop(dot, Clamp01(p.Y) * PreviewHeight - dot.Height / 2.0);
                dot.Visibility = Visibility.Visible;
            }

            if (hasHand && hasProjectedPointer && !_complete)
            {
                double width = ActualWidth > 1 ? ActualWidth : SystemParameters.PrimaryScreenWidth;
                double height = ActualHeight > 1 ? ActualHeight : SystemParameters.PrimaryScreenHeight;
                double x = Clamp01(projectedPointer.X) * width;
                double y = Clamp01(projectedPointer.Y) * height;
                _liveCursorOuter.Stroke = readyToCapture ? Brush("#37E39B") : Brush("#FFB941");
                _liveCursorOuter.Fill = readyToCapture ? Brush("#2637E39B") : Brush("#20FFB941");
                _liveCursorInner.Fill = readyToCapture ? Brush("#37E39B") : Brush("#FFB941");
                _liveCursorLabel.Foreground = readyToCapture ? Brush("#37E39B") : Brush("#FFB941");
                Canvas.SetLeft(_liveCursorOuter, x - _liveCursorOuter.Width / 2.0);
                Canvas.SetTop(_liveCursorOuter, y - _liveCursorOuter.Height / 2.0);
                Canvas.SetLeft(_liveCursorInner, x - _liveCursorInner.Width / 2.0);
                Canvas.SetTop(_liveCursorInner, y - _liveCursorInner.Height / 2.0);
                _liveCursorLabel.Measure(new Size(double.PositiveInfinity, double.PositiveInfinity));
                double labelWidth = _liveCursorLabel.DesiredSize.Width;
                double labelHeight = _liveCursorLabel.DesiredSize.Height;
                double labelTop = y < height * 0.78 ? y + 23 : y - labelHeight - 4;
                Canvas.SetLeft(_liveCursorLabel, Math.Max(4, Math.Min(width - labelWidth - 4, x + 17)));
                Canvas.SetTop(_liveCursorLabel, Math.Max(4, Math.Min(height - labelHeight - 4, labelTop)));
                _liveCursorOuter.Visibility = Visibility.Visible;
                _liveCursorInner.Visibility = Visibility.Visible;
                _liveCursorLabel.Visibility = Visibility.Visible;
            }
            else
            {
                _liveCursorOuter.Visibility = Visibility.Collapsed;
                _liveCursorInner.Visibility = Visibility.Collapsed;
                _liveCursorLabel.Visibility = Visibility.Collapsed;
            }

            _previewStatus.Text = String.IsNullOrWhiteSpace(state) ? (hasHand ? "Mão detectada." : "Mão não detectada.") : state;
            _previewStatus.Foreground = readyToCapture ? Brush("#37E39B") : (hasHand ? Brush("#FFB941") : Brush("#F08A8A"));
            if (_complete)
                _previewStatus.Foreground = Brush("#37E39B");
        }

        public void ShowCompleted(double rms, bool saved)
        {
            ShowCompleted(rms, null, saved);
        }

        public void ShowCompleted(double rms, double[] pointErrors, bool saved)
        {
            _complete = true;
            _outer.Visibility = Visibility.Collapsed;
            _inner.Visibility = Visibility.Collapsed;
            _crossH.Visibility = Visibility.Collapsed;
            _crossV.Visibility = Visibility.Collapsed;
            _liveCursorOuter.Visibility = Visibility.Collapsed;
            _liveCursorInner.Visibility = Visibility.Collapsed;
            _liveCursorLabel.Visibility = Visibility.Collapsed;
            _headline.Text = saved ? "CALIBRAÇÃO SALVA" : "CALIBRAÇÃO CALCULADA";
            _status.Text = "Erro RMS do ajuste: " + (rms * 100.0).ToString("0.0") + "% da tela. ";

            if (pointErrors != null && pointErrors.Length > 0)
            {
                int worst = 0;
                for (int i = 1; i < pointErrors.Length; i++)
                    if (pointErrors[i] > pointErrors[worst]) worst = i;
                _status.Text += "Maior resíduo de ajuste: alvo #" + (worst + 1) + " (" +
                    (pointErrors[worst] * 100.0).ToString("0.0") + "%). ";
                if (rms <= 0.035 && pointErrors[worst] <= 0.060)
                    _status.Text += "Bom ajuste nos pontos capturados.";
                else if (rms <= 0.065)
                    _status.Text += "Ajuste utilizável; confira os cantos fisicamente.";
                else
                    _status.Text += "Ajuste pode ser impreciso; considere repetir.";
            }
            else
            {
                _status.Text += rms <= 0.035 ? "Bom ajuste médio nos pontos capturados." :
                    (rms <= 0.065 ? "Ajuste utilizável; confira os cantos fisicamente." :
                     "Ajuste pode ser impreciso; considere repetir.");
            }
            _footer.Text = "ENTER = voltar ao Arco   ·   ESC = fechar";
            LayoutVisuals();
        }

        private void OnKeyDown(object sender, KeyEventArgs e)
        {
            if (e.Key == Key.Escape)
            {
                if (!_complete)
                {
                    EventHandler cancel = CancelRequested;
                    if (cancel != null) cancel(this, EventArgs.Empty);
                }
                Close();
                e.Handled = true;
                return;
            }
            if (e.Key == Key.R)
            {
                EventHandler restart = RestartRequested;
                if (restart != null) restart(this, EventArgs.Empty);
                e.Handled = true;
                return;
            }
            if (e.Key == Key.Enter || e.Key == Key.Space)
            {
                if (_complete)
                {
                    Close();
                }
                else
                {
                    EventHandler capture = CaptureRequested;
                    if (capture != null) capture(this, EventArgs.Empty);
                }
                e.Handled = true;
            }
        }

        private void LayoutVisuals()
        {
            double width = ActualWidth > 1 ? ActualWidth : SystemParameters.PrimaryScreenWidth;
            double height = ActualHeight > 1 ? ActualHeight : SystemParameters.PrimaryScreenHeight;
            Canvas.SetLeft(_headline, 0);
            Canvas.SetTop(_headline, Math.Max(24, height * 0.035));
            _headline.Width = width;
            Canvas.SetLeft(_status, Math.Max(20, (width - _status.Width) / 2.0));
            Canvas.SetTop(_status, Math.Max(65, height * 0.09));
            Canvas.SetLeft(_footer, 0);
            Canvas.SetTop(_footer, height - 45);
            _footer.Width = width;
            PlacePreviewPanel();
        }

        private void PlaceTarget()
        {
            if (_canvas == null || _targetIndex < 0 || _targetIndex >= ScreenCalibrationModel.TargetCount) return;
            double width = ActualWidth, height = ActualHeight;
            if (width <= 1 || height <= 1) return;
            Point p = ScreenCalibrationModel.GetVisualTarget(_targetIndex);
            double x = p.X * width, y = p.Y * height;
            Canvas.SetLeft(_outer, x - _outer.Width / 2.0);
            Canvas.SetTop(_outer, y - _outer.Height / 2.0);
            Canvas.SetLeft(_inner, x - _inner.Width / 2.0);
            Canvas.SetTop(_inner, y - _inner.Height / 2.0);
            _crossH.X1 = x - 28; _crossH.X2 = x + 28; _crossH.Y1 = y; _crossH.Y2 = y;
            _crossV.X1 = x; _crossV.X2 = x; _crossV.Y1 = y - 28; _crossV.Y2 = y + 28;
        }

        private void PlacePreviewPanel()
        {
            if (_previewPanel == null) return;
            double width = ActualWidth > 1 ? ActualWidth : SystemParameters.PrimaryScreenWidth;
            double height = ActualHeight > 1 ? ActualHeight : SystemParameters.PrimaryScreenHeight;
            Point target = ScreenCalibrationModel.GetVisualTarget(Math.Max(0, Math.Min(ScreenCalibrationModel.TargetCount - 1, _targetIndex)));
            double left = target.X < 0.5 ? width - PreviewPanelWidth - 16 : 16;
            double top = target.Y < 0.5
                ? height - PreviewPanelHeight - 56
                : Math.Max(112, Math.Min(height - PreviewPanelHeight - 56, height * 0.18));
            Canvas.SetLeft(_previewPanel, Math.Max(8, left));
            Canvas.SetTop(_previewPanel, Math.Max(8, top));
        }

        private static Brush Brush(string color)
        {
            SolidColorBrush brush = (SolidColorBrush)new BrushConverter().ConvertFromString(color);
            brush.Freeze();
            return brush;
        }

        private static double Clamp01(double value)
        {
            if (Double.IsNaN(value) || Double.IsInfinity(value)) return 0.5;
            return Math.Max(0.0, Math.Min(1.0, value));
        }
    }
}
