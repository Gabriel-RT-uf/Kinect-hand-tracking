using System;
using System.Runtime.InteropServices;

namespace KinectAirMouse
{
    public static class MouseController
    {
        [DllImport("user32.dll")]
        private static extern bool SetCursorPos(int x, int y);

        [DllImport("user32.dll")]
        private static extern int GetSystemMetrics(int nIndex);

        private const int SM_CXSCREEN = 0;
        private const int SM_CYSCREEN = 1;

        [DllImport("user32.dll")]
        private static extern void mouse_event(
            uint dwFlags, uint dx, uint dy, uint dwData, UIntPtr dwExtraInfo);

        private const uint LeftDown = 0x0002;
        private const uint LeftUp = 0x0004;
        private const uint RightDown = 0x0008;
        private const uint RightUp = 0x0010;

        public static void MoveNormalized(double nx, double ny)
        {
            // Usa as dimensões físicas da tela via Win32.
            // Isso evita depender de System.Windows.Forms e também lida melhor
            // com escalonamento/DPI do Windows.
            int screenWidth = GetSystemMetrics(SM_CXSCREEN);
            int screenHeight = GetSystemMetrics(SM_CYSCREEN);

            if (screenWidth <= 1 || screenHeight <= 1)
                return;

            int x = (int)Math.Round(nx * (screenWidth - 1));
            int y = (int)Math.Round(ny * (screenHeight - 1));
            x = Math.Max(0, Math.Min(screenWidth - 1, x));
            y = Math.Max(0, Math.Min(screenHeight - 1, y));
            SetCursorPos(x, y);
        }

        public static void LeftClick()
        {
            mouse_event(LeftDown, 0, 0, 0, UIntPtr.Zero);
            mouse_event(LeftUp, 0, 0, 0, UIntPtr.Zero);
        }

        public static void RightClick()
        {
            mouse_event(RightDown, 0, 0, 0, UIntPtr.Zero);
            mouse_event(RightUp, 0, 0, 0, UIntPtr.Zero);
        }
    }
}
