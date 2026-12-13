using System.Buffers.Binary;
using System.Security.Cryptography;

namespace RideLog;

// One writer per ride. BLE callbacks only enqueue packets.
public sealed class RideWriter : IDisposable
{
    readonly StreamWriter file;
    readonly byte[] resume = RandomNumberGenerator.GetBytes(14);
    static readonly string[] Sensors = ["BMI270", "LSM6DSOW", "MPU6050"];
    static readonly string[] Modes = ["Grip check", "Ready", "Turn", "Brake", "Accel", "Fault"];
    uint previous;
    ushort seq;
    long elapsed, lastArrival;
    int segment;
    public int Count { get; private set; }
    public long Lost { get; private set; }
    public int Pauses { get; private set; }
    public string Source { get; private set; } = "";
    public string Signal { get; private set; } = "";
    public double Forward { get; private set; }
    public byte[] Request => Count == 0 ? resume[..8] : (byte[])resume.Clone();

    public RideWriter(Stream output)
    {
        file = new StreamWriter(output);
        file.WriteLine("phone_ms,link,segment,sensor_us,elapsed_us,seq,missing,interval_us,sensor,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,state,learned,demo,forward_g");
    }

    public void Append(byte[] packet, long arrivalMs, int link)
    {
        if (packet.Length is 0 or > 240 || packet.Length % 20 != 0)
            throw new InvalidDataException("Unexpected glove packet size");
        for (int i = 0; i < packet.Length; i += 20)
        {
            var frame = packet.AsSpan(i, 20);
            var us = BinaryPrimitives.ReadUInt32LittleEndian(frame);
            var n = BinaryPrimitives.ReadUInt16LittleEndian(frame[4..]);
            int sensor = (frame[18] >> 3) & 3, mode = frame[18] & 7;
            if (sensor >= Sensors.Length || mode >= Modes.Length || frame[18] >= 128)
                throw new InvalidDataException("Unknown glove format");
            uint dt = unchecked(us - previous);
            if (Count > 0 && dt == 0 && seq == n) continue;
            int skipped = unchecked((ushort)(n - seq - 1));
            // Unsigned differences tolerate normal micros() and sequence wrap.
            if (Count == 0 || dt > (arrivalMs - lastArrival + 15000) * 1000L ||
                (dt < 1000000 && skipped > 2000))
            {
                if (Count > 0) { segment++; Pauses++; }
                dt = 0;
                skipped = 0;
                elapsed = 0;
            }
            else if (dt > 30000) Pauses++;
            previous = us;
            seq = n;
            lastArrival = arrivalMs;
            elapsed += dt;
            Lost += skipped;
            Source = Sensors[sensor];
            int learned = (frame[18] >> 5) & 1, demo = (frame[18] >> 6) & 1;
            Signal = demo != 0 ? "Demo" : mode == 1 && learned != 0 ? "Steady" : Modes[mode];
            Forward = unchecked((sbyte)frame[19]) / 100d;
            double a = sensor == 0 ? 4096 : 8192;
            double g = sensor switch { 1 => 1 / .035, 2 => 32.8, _ => 16.384 };
            double Axis(int offset, double scale) => BinaryPrimitives.ReadInt16LittleEndian(packet.AsSpan(i + offset)) / scale;
            file.WriteLine(FormattableString.Invariant($"{arrivalMs},{link},{segment},{us},{elapsed},{n},{skipped},{dt},{Source},{Axis(6,a):F7},{Axis(8,a):F7},{Axis(10,a):F7},{Axis(12,g):F5},{Axis(14,g):F5},{Axis(16,g):F5},{Modes[mode]},{learned},{demo},{Forward:F2}"));
            frame[..6].CopyTo(resume.AsSpan(8));
            Count++;
        }
    }
    public void Flush() => file.Flush();
    public void Dispose() => file.Dispose();
}
