using System;
using System.ComponentModel;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;

// Reads only the multi-axis HID collection. 3DxWare can remain installed.
public sealed class SpaceMouseInput : NativeWindow
{
    [StructLayout(LayoutKind.Sequential)]
    private struct RawInputDevice
    {
        public ushort UsagePage, Usage;
        public uint Flags;
        public IntPtr Window;
    }

    [DllImport("user32.dll", SetLastError = true)]
    private static extern bool RegisterRawInputDevices(
        RawInputDevice[] devices, uint count, uint size);

    [DllImport("user32.dll")]
    private static extern uint GetRawInputData(
        IntPtr input, uint command, byte[] data, ref uint size, uint headerSize);

    [DllImport("user32.dll", EntryPoint = "GetRawInputDeviceInfoW")]
    private static extern uint GetRawInputDeviceInfo(
        IntPtr device, uint command, byte[] data, ref uint size);

    [DllImport("user32.dll")]
    private static extern IntPtr GetForegroundWindow();

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern int GetWindowText(IntPtr window, StringBuilder text, int size);

    private readonly short[] axes = new short[6];
    private readonly DateTime[] lastReport = new DateTime[2];
    private readonly string statePath;
    private IntPtr lastDevice;
    private bool supportedDevice;

    private SpaceMouseInput(string path)
    {
        statePath = path;
        CreateHandle(new CreateParams { Parent = new IntPtr(-3) }); // HWND_MESSAGE
        var device = new RawInputDevice { UsagePage = 1, Usage = 8, Flags = 0x100, Window = Handle };
        if (!RegisterRawInputDevices(new[] { device }, 1, (uint)Marshal.SizeOf(device)))
        {
            DestroyHandle();
            throw new Win32Exception(Marshal.GetLastWin32Error());
        }
    }

    public static Action Start(string path)
    {
        Exception failure = null;
        SpaceMouseInput input = null;
        using (var ready = new ManualResetEventSlim())
        {
            var thread = new Thread(() =>
            {
                try { input = new SpaceMouseInput(path); }
                catch (Exception error) { failure = error; }
                finally { ready.Set(); }
                if (input != null)
                {
                    using (var timer = new System.Windows.Forms.Timer { Interval = 32 })
                    {
                        timer.Tick += (sender, args) => input.WriteState();
                        timer.Start();
                        Application.Run();
                    }
                    input.DestroyHandle();
                }
            });
            thread.IsBackground = true;
            thread.SetApartmentState(ApartmentState.STA);
            thread.Start();
            ready.Wait();
            if (failure != null)
                throw new InvalidOperationException("Could not register the SpaceMouse.", failure);
            return () => { input.PostClose(); thread.Join(1000); };
        }
    }

    [DllImport("user32.dll")]
    private static extern bool PostMessage(IntPtr window, uint message, IntPtr wParam, IntPtr lParam);

    private void PostClose()
    {
        PostMessage(Handle, 0x0010, IntPtr.Zero, IntPtr.Zero);
    }

    protected override void WndProc(ref Message message)
    {
        if (message.Msg == 0x0010)
        {
            Application.ExitThread();
            return;
        }
        if (message.Msg == 0x00FF)
            ReadReports(message.LParam);
        base.WndProc(ref message);
    }

    private void ReadReports(IntPtr input)
    {
        uint header = (uint)(8 + 2 * IntPtr.Size);
        uint size = 0;
        if (GetRawInputData(input, 0x10000003, null, ref size, header) != 0 ||
            size < header + 8 || size > 4096)
            return;
        var packet = new byte[size];
        if (GetRawInputData(input, 0x10000003, packet, ref size, header) != size ||
            BitConverter.ToUInt32(packet, 0) != 2)
            return;
        var device = IntPtr.Size == 8
            ? new IntPtr(BitConverter.ToInt64(packet, 8))
            : new IntPtr(BitConverter.ToInt32(packet, 8));
        if (device != lastDevice)
        {
            lastDevice = device;
            supportedDevice = IsSpaceMouse(device);
            Array.Clear(axes, 0, axes.Length);
            Array.Clear(lastReport, 0, lastReport.Length);
        }
        if (!supportedDevice)
            return;
        int width = BitConverter.ToInt32(packet, (int)header);
        int count = BitConverter.ToInt32(packet, (int)header + 4);
        int start = (int)header + 8;
        if (width < 7 || count < 1 || count > ((int)size - start) / width)
            return;
        for (int offset = start; offset < start + width * count; offset += width)
        {
            int id = packet[offset];
            if (id == 1)
                ReadAxes(packet, offset + 1, 0);
            if (id == 2 || (id == 1 && width >= 13))
                ReadAxes(packet, offset + (id == 2 ? 1 : 7), 1);
        }
    }

    private static bool IsSpaceMouse(IntPtr device)
    {
        uint size = 32;
        var info = new byte[size];
        BitConverter.GetBytes(size).CopyTo(info, 0);
        if (GetRawInputDeviceInfo(device, 0x2000000b, info, ref size) == uint.MaxValue)
            return false;
        uint vendor = BitConverter.ToUInt32(info, 8);
        uint product = BitConverter.ToUInt32(info, 12);
        return vendor == 0x256f || (vendor == 0x046d && (product & 0xff00) == 0xc600);
    }

    private void ReadAxes(byte[] packet, int start, int group)
    {
        for (int axis = 0; axis < 3; axis++)
            axes[group * 3 + axis] = BitConverter.ToInt16(packet, start + axis * 2);
        lastReport[group] = DateTime.UtcNow;
    }

    private void WriteState()
    {
        DateTime now = DateTime.UtcNow;
        if ((now - lastReport[0]).TotalMilliseconds > 200 &&
            (now - lastReport[1]).TotalMilliseconds > 200)
            return;
        var title = new StringBuilder(256);
        GetWindowText(GetForegroundWindow(), title, title.Capacity);
        if (title.ToString().IndexOf("Gazebo", StringComparison.OrdinalIgnoreCase) < 0)
        {
            Array.Clear(axes, 0, axes.Length);
            return;
        }
        var state = new byte[20];
        BitConverter.GetBytes((now.Ticks - 621355968000000000L) / 10000).CopyTo(state, 0);
        for (int axis = 0; axis < axes.Length; axis++)
            if ((now - lastReport[axis / 3]).TotalMilliseconds <= 200)
                BitConverter.GetBytes(axes[axis]).CopyTo(state, 8 + axis * 2);
        try
        {
            using (var file = new FileStream(statePath, FileMode.OpenOrCreate, FileAccess.Write,
                                            FileShare.ReadWrite | FileShare.Delete))
                file.Write(state, 0, state.Length);
        }
        catch (IOException) { }  // A transient shared-file conflict clears on the next tick.
    }
}
