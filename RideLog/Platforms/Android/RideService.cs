using Android.App;
using Android.Bluetooth;
using Android.Content;
using Android.Content.PM;
using Android.OS;
using System.Diagnostics;
using OperationCanceledException = System.OperationCanceledException;

namespace RideLog;

public sealed record Reading(string Message, bool Active = false, long Ms = 0, int Samples = 0,
    int Hz = 0, long Lost = 0, int Pauses = 0, string Sensor = "", string Signal = "", double Forward = 0);

[Service(Exported = false, ForegroundServiceType = ForegroundService.TypeConnectedDevice)]
public sealed class RideService : Service
{
    public static volatile Reading State = new("Ready");
    public static volatile string? CurrentFile;
    public static string Folder => Path.Combine(FileSystem.AppDataDirectory, "rides");
    const string ChannelId = "recording";
    const int Id = 42;
    readonly CancellationTokenSource cancel = new();
    bool started;
    NotificationManager Manager => (NotificationManager)GetSystemService(NotificationService)!;

    public override IBinder? OnBind(Intent? intent) => null;

    Notification Notice(string text)
    {
        var flags = PendingIntentFlags.Immutable | PendingIntentFlags.UpdateCurrent;
        var open = PendingIntent.GetActivity(this, 0, new Intent(this, typeof(MainActivity)).SetFlags(ActivityFlags.SingleTop), flags);
        var stop = PendingIntent.GetService(this, 1, new Intent(this, typeof(RideService)).SetAction("stop"), flags);
        return new Notification.Builder(this, ChannelId)
            .SetContentTitle("Glove Ride Log")!.SetContentText(text)!
            .SetSmallIcon(Android.Resource.Drawable.StatSysDataBluetooth)!
            .SetContentIntent(open)!.SetOngoing(true)!.SetOnlyAlertOnce(true)!
            .AddAction(new Notification.Action.Builder(null, "Stop", stop).Build())!.Build();
    }

    public override StartCommandResult OnStartCommand(Intent? intent, StartCommandFlags flags, int startId)
    {
        if (intent?.Action == "stop")
        {
            cancel.Cancel();
            if (!started) StopSelf();
        }
        else if (!started)
        {
            started = true;
            Manager.CreateNotificationChannel(new NotificationChannel(ChannelId, "Ride recorder", NotificationImportance.Low));
            State = new("Finding glove", true);
            StartForeground(Id, Notice(State.Message), ForegroundService.TypeConnectedDevice);
            _ = Task.Run(Record);
        }
        return StartCommandResult.NotSticky;
    }

    public override void OnDestroy()
    {
        cancel.Cancel();
        base.OnDestroy();
    }

    async Task Record()
    {
        var ct = cancel.Token;
        PowerManager.WakeLock? wake = null;
        string? path = null;
        string? error = null;
        try
        {
            wake = ((PowerManager)GetSystemService(PowerService)!).NewWakeLock(WakeLockFlags.Partial, "RideLog:Capture");
            wake!.Acquire(30 * 60 * 1000L);
            var device = await new GloveScan().Find(this, ct);
            Directory.CreateDirectory(Folder);
            path = Path.Combine(Folder, DateTime.UtcNow.ToString("'ride-'yyyyMMdd-HHmmss-fff'Z.csv'", System.Globalization.CultureInfo.InvariantCulture));
            CurrentFile = path;
            using var log = new RideWriter(new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.Read));
            var timer = Stopwatch.StartNew();
            long Now() => timer.ElapsedMilliseconds;
            int link = 0, lastCount = 0, rate = 0;
            long lastFlush = 0, lastUi = 0, lastData = 0;
            while (!ct.IsCancellationRequested)
            {
                string status = log.Count == 0 ? "Connecting" : "Reconnecting";
                State = State with { Message = status, Hz = 0, Signal = "", Forward = 0 };
                Manager.Notify(Id, Notice(status));
                var callback = new GloveLink(log.Request, Now);
#pragma warning disable CA1422 // Keep the Android 12+ BLE overload for older phones.
                var gatt = device.ConnectGatt(this, false, callback, BluetoothTransports.Le)
                    ?? throw new IOException("Could not open Bluetooth connection");
#pragma warning restore CA1422
                link++;
                var queue = callback.Queue.Reader;
                bool live = false;
                try
                {
                    using var timeout = CancellationTokenSource.CreateLinkedTokenSource(ct);
                    timeout.CancelAfter(8000);
                    while (await queue.WaitToReadAsync(timeout.Token))
                    {
                        timeout.CancelAfter(3500);
                        while (queue.TryRead(out var p)) log.Append(p.Bytes, p.Ms, link);
                        long ms = lastData = Now();
                        if (ms - lastFlush >= 1000)
                        {
                            log.Flush();
                            rate = (int)Math.Round(1000d * (log.Count - lastCount) / (ms - lastFlush));
                            lastFlush = ms;
                            lastCount = log.Count;
                        }
                        if (!live || ms - lastUi >= 200)
                        {
                            State = new("Recording", true, ms, log.Count, rate, log.Lost, log.Pauses,
                                        log.Source, log.Signal, log.Forward);
                            lastUi = ms;
                        }
                        if (!live) Manager.Notify(Id, Notice("Recording · " + log.Source));
                        live = true;
                    }
                }
                catch (OperationCanceledException) { }
                finally
                {
                    callback.Queue.Writer.TryComplete();
                    gatt.Close();
                    while (queue.TryRead(out var p)) log.Append(p.Bytes, p.Ms, link);
                    log.Flush();
                    State = State with { Samples = log.Count, Ms = Now(), Lost = log.Lost, Pauses = log.Pauses };
                }
                if (ct.IsCancellationRequested) break;
                if (Now() - lastData > (log.Count == 0 ? 16000 : 90000))
                    throw new IOException(log.Count == 0 ? "No IMU data. Check glove and firmware." : "Link lost · partial ride saved");
                await Task.Delay(500, ct);
            }
        }
        catch (OperationCanceledException) { }
        catch (Exception ex) { error = ex.Message; }
        finally
        {
            if (wake?.IsHeld == true) wake.Release();
            if (path != null && State.Samples == 0 && error == null)
            {
                try { if (!File.ReadLines(path).Skip(1).Any()) File.Delete(path); }
                catch (IOException) { /* Preserve partial files on storage errors. */ }
            }
            CurrentFile = null;
            StopForeground(StopForegroundFlags.Remove);
            StopSelf();
            State = State with { Active = false, Message = error ?? (State.Samples > 0 ? "Ride saved" : "Ready") };
        }
    }
}
