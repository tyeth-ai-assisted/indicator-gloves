using System.Buffers.Binary;
using System.Globalization;
using RideLog;

CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("fr-FR");
static void Check(bool ok) { if (!ok) throw new InvalidDataException("Recorder test failed"); }
static byte[] Sample(int n, byte sensor = 0)
{
    byte[] data = new byte[20];
    BinaryPrimitives.WriteUInt32LittleEndian(data, unchecked(0xffff0000u + (uint)n * 10000u));
    BinaryPrimitives.WriteUInt16LittleEndian(data.AsSpan(4), (ushort)n);
    BinaryPrimitives.WriteInt16LittleEndian(data.AsSpan(6), (short)(sensor == 0 ? -4096 : -8192));
    BinaryPrimitives.WriteInt16LittleEndian(data.AsSpan(16), 100);
    data[18] = (byte)(sensor << 3 | 32 | 3);
    data[19] = 241;
    return data;
}
foreach (int hz in new[] { 200, 208 })
{
    using var buffer = new MemoryStream();
    using var fifo = new RideWriter(buffer);
    for (int n = 0; n < hz*1200; n += 12)
    {
        var burst = new byte[240];
        for (int j = 0; j < 12; ++j)
        {
            var frame = Sample(n+j, (byte)(hz == 208 ? 1 : 0));
            uint us = unchecked(0xffff0000u + (uint)((n+j)*1000000L/hz));
            BinaryPrimitives.WriteUInt32LittleEndian(frame, us);
            frame.CopyTo(burst, j*20);
        }
        fifo.Append(burst, n*1000L/hz, 1);
        if (n % hz == 0) fifo.Flush();
    }
    fifo.Flush();
    Check(fifo.Count == hz*1200 && fifo.Lost == 0 && fifo.Pauses == 0);
    Console.WriteLine($"20 min at {hz} Hz, {fifo.Count} rows, {buffer.Length} CSV bytes");
}

using var stream = new MemoryStream();
using var ride = new RideWriter(stream);
var key = ride.Request;
Check(key.Length == 8);
for (int i = 0; i < 120000; i += 10)
{
    var packet = Enumerable.Range(i, 10).SelectMany(n => Sample(n)).ToArray();
    ride.Append(packet, i * 10, i < 65000 ? 1 : 2);
    if (i % 100 == 0) ride.Flush();
}
ride.Flush();
Check(ride.Count == 120000 && ride.Lost == 0 && ride.Pauses == 0);
Check(ride.Request.SequenceEqual(key.Concat(Sample(119999).Take(6))));
Console.WriteLine($"20 min at 100 Hz, {ride.Count} rows, {stream.Length} CSV bytes");
ride.Append(Sample(119999), 1200000, 2);
ride.Append(Sample(120005, 1), 1200060, 3);
Check(ride.Lost == 5 && ride.Pauses == 1 && ride.Count == 120001);
ride.Append(Sample(120006, 2), 1200070, 3);
ride.Append(new byte[20], 1200080, 4);
Check(ride.Pauses == 2 && ride.Lost == 5);
try { ride.Append(new byte[19], 0, 4); throw new Exception("Accepted short frame"); }
catch (InvalidDataException) {}
ride.Flush();
stream.Position = 0;
using var reader = new StreamReader(stream);
Check(reader.ReadLine()!.Split(',').Length == 19);
for (int n = 0; n < 120000; n++)
{
    var fields = reader.ReadLine()!.Split(',');
    Check(fields.Length == 19 && fields[4] == (10000L*n).ToString() && fields[9] == "-1.0000000" && fields[18] == "-0.15");
}
Check(reader.ReadLine()!.Contains(",5,60000,LSM6DSOW,-1.0000000,") && ride.Signal == "Grip check");
Check(reader.ReadLine()!.Contains(",3.04878,Brake,1,0,-0.15"));
Check(reader.ReadLine()!.StartsWith("1200080,4,1,0,0,"));
Console.WriteLine("PASS timestamp + sequence rollover, resume, duplicate, loss, reset, scales, malformed packet and CSV locale");
