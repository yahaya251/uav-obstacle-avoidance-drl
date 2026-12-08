# Measure and set the visible Windows frame in physical pixels, including its title bar.
if (-not ('Wia3002.QemuWindow' -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.ComponentModel;
using System.Runtime.InteropServices;

namespace Wia3002
{
    public static class QemuWindow
    {
        [StructLayout(LayoutKind.Sequential)]
        private struct Rect
        {
            public int Left, Top, Right, Bottom;
            public int Width => Right - Left;
            public int Height => Bottom - Top;
        }

        [DllImport("user32.dll")]
        private static extern IntPtr SetThreadDpiAwarenessContext(IntPtr context);

        [DllImport("user32.dll", SetLastError = true)]
        private static extern bool GetWindowRect(IntPtr window, out Rect rect);

        [DllImport("dwmapi.dll")]
        private static extern int DwmGetWindowAttribute(IntPtr window, uint attribute, out Rect rect, int size);

        [DllImport("user32.dll")]
        private static extern bool IsIconic(IntPtr window);

        [DllImport("user32.dll")]
        private static extern bool IsZoomed(IntPtr window);

        [DllImport("user32.dll")]
        private static extern bool ShowWindow(IntPtr window, int command);

        [DllImport("user32.dll", SetLastError = true)]
        private static extern bool SetWindowPos(IntPtr window, IntPtr after, int x, int y, int width, int height, uint flags);

        private static Rect Bounds(IntPtr window, out Rect outer)
        {
            if (!GetWindowRect(window, out outer))
                throw new Win32Exception(Marshal.GetLastWin32Error());
            const uint extendedFrameBounds = 9;
            if (DwmGetWindowAttribute(window, extendedFrameBounds, out Rect frame, Marshal.SizeOf<Rect>()) == 0 &&
                frame.Width > 0 && frame.Height > 0)
                return frame;
            return outer;
        }

        public static int[] Measure(IntPtr window)
        {
            IntPtr previous = SetThreadDpiAwarenessContext(new IntPtr(-4)); // Per-monitor aware v2.
            try
            {
                Rect frame = Bounds(window, out _);
                return new[] { frame.Width, frame.Height };
            }
            finally { if (previous != IntPtr.Zero) SetThreadDpiAwarenessContext(previous); }
        }

        public static void Resize(IntPtr window, int width, int height)
        {
            IntPtr previous = SetThreadDpiAwarenessContext(new IntPtr(-4));
            try
            {
                const int restore = 9;
                if (IsIconic(window) || IsZoomed(window)) ShowWindow(window, restore);
                Rect frame = Bounds(window, out Rect outer);
                if (frame.Width == width && frame.Height == height) return;
                const uint keepPosition = 0x0002, keepZOrder = 0x0004, noActivate = 0x0010;
                if (!SetWindowPos(window, IntPtr.Zero, 0, 0, width + outer.Width - frame.Width,
                    height + outer.Height - frame.Height, keepPosition | keepZOrder | noActivate))
                    throw new Win32Exception(Marshal.GetLastWin32Error());
            }
            finally { if (previous != IntPtr.Zero) SetThreadDpiAwarenessContext(previous); }
        }
    }
}
'@
}

function Set-QemuWindowSize {
    param([System.Diagnostics.Process]$Guest, [int]$Width, [int]$Height)

    for ($attempt = 0; $attempt -lt 24; $attempt++) {
        $Guest.Refresh()
        if ($Guest.HasExited) { throw 'QEMU exited before creating its graphical window.' }
        $window = $Guest.MainWindowHandle
        if ($window -ne [IntPtr]::Zero) {
            [Wia3002.QemuWindow]::Resize($window, $Width, $Height)
            $size = [Wia3002.QemuWindow]::Measure($window)
            if ($size[0] -eq $Width -and $size[1] -eq $Height) {
                Write-Output "QEMU window: ${Width}x${Height} physical pixels."
                return
            }
        }
        Start-Sleep -Milliseconds 250
    }
    throw "QEMU is open, but its window did not reach ${Width}x${Height} physical pixels."
}
