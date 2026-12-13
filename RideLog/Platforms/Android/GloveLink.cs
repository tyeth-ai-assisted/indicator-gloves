using Android.Bluetooth;
using Android.Bluetooth.LE;
using Android.Content;
using Android.OS;
using Java.Util;
using System.Threading.Channels;
using ScanMode = Android.Bluetooth.LE.ScanMode;

namespace RideLog;

sealed class GloveScan : ScanCallback
{
    readonly TaskCompletionSource<BluetoothDevice> found = new(TaskCreationOptions.RunContinuationsAsynchronously);
    public override void OnScanResult(ScanCallbackType type, ScanResult? result)
    {
        if (result?.Device is { } device) found.TrySetResult(device);
    }
    public override void OnScanFailed(ScanFailure error) =>
        found.TrySetException(new IOException($"Bluetooth scan failed ({error})"));

    public async Task<BluetoothDevice> Find(Context context, CancellationToken cancel)
    {
        var manager = (BluetoothManager)context.GetSystemService(Context.BluetoothService)!;
        var scanner = manager.Adapter?.BluetoothLeScanner ?? throw new IOException("Switch Bluetooth on to record");
        var filter = new ScanFilter.Builder().SetServiceUuid(new ParcelUuid(GloveLink.ServiceId))!.Build()!;
        var settings = new ScanSettings.Builder().SetScanMode(ScanMode.LowLatency)!.Build();
        scanner.StartScan([filter], settings, this);
        try { return await found.Task.WaitAsync(TimeSpan.FromSeconds(15), cancel); }
        catch (TimeoutException) { throw new IOException("No glove found. Check power and Bluetooth range."); }
        finally { scanner.StopScan(this); }
    }
}

sealed class GloveLink(byte[] request, Func<long> clock) : BluetoothGattCallback
{
    public static readonly UUID ServiceId = UUID.FromString("9a21f100-fb67-48e1-a035-cc7907acb031")!;
    static readonly UUID Tx = UUID.FromString("9a21f101-fb67-48e1-a035-cc7907acb031")!;
    static readonly UUID Control = UUID.FromString("9a21f102-fb67-48e1-a035-cc7907acb031")!;
    static readonly UUID Cccd = UUID.FromString("00002902-0000-1000-8000-00805f9b34fb")!;
    public readonly Channel<(byte[] Bytes, long Ms)> Queue = Channel.CreateBounded<(byte[], long)>(2048);

    // Run one GATT operation at a time. On failure let the service reconnect
    // from the last record actually consumed by the writer.
    void Check(Func<bool> operation)
    {
        try { if (operation()) return; }
        catch (Exception) { /* Adapter switched off or permission revoked */ }
        Queue.Writer.TryComplete();
    }

    public override void OnConnectionStateChange(BluetoothGatt? gatt, GattStatus status, ProfileState state)
    {
        if (gatt == null || status != GattStatus.Success || state == ProfileState.Disconnected)
            Queue.Writer.TryComplete();
        else if (state == ProfileState.Connected)
            Check(() => gatt.RequestMtu(247) || gatt.DiscoverServices());
    }

    public override void OnMtuChanged(BluetoothGatt? gatt, int mtu, GattStatus status) =>
        Check(() => gatt!.DiscoverServices());

#pragma warning disable CA1422, CS0618 // Android 12 compatibility paths
    public override void OnServicesDiscovered(BluetoothGatt? gatt, GattStatus status) => Check(() =>
    {
        if (status != GattStatus.Success) return false;
        var tx = gatt!.GetService(ServiceId)?.GetCharacteristic(Tx);
        var descriptor = tx?.GetDescriptor(Cccd);
        if (descriptor == null || !gatt.SetCharacteristicNotification(tx, true)) return false;
        byte[] enable = [1, 0];
        if (OperatingSystem.IsAndroidVersionAtLeast(33)) return gatt.WriteDescriptor(descriptor, enable) == 0;
        return descriptor.SetValue(enable) && gatt.WriteDescriptor(descriptor);
    });

    public override void OnDescriptorWrite(BluetoothGatt? gatt, BluetoothGattDescriptor? d, GattStatus status) => Check(() =>
    {
        var rx = gatt!.GetService(ServiceId)?.GetCharacteristic(Control);
        if (status != GattStatus.Success || rx == null) return false;
        if (OperatingSystem.IsAndroidVersionAtLeast(33))
            return gatt.WriteCharacteristic(rx, request, (int)GattWriteType.Default) == 0;
        return rx.SetValue(request) && gatt.WriteCharacteristic(rx);
    });

    public override void OnCharacteristicWrite(BluetoothGatt? gatt, BluetoothGattCharacteristic? c, GattStatus status)
    {
        if (status != GattStatus.Success) Queue.Writer.TryComplete();
    }

    public override void OnCharacteristicChanged(BluetoothGatt? gatt, BluetoothGattCharacteristic? c) =>
        Receive(c?.GetValue());

    public override void OnCharacteristicChanged(BluetoothGatt? gatt, BluetoothGattCharacteristic? c, byte[]? value) =>
        Receive(value);
#pragma warning restore CA1422, CS0618

    void Receive(byte[]? value)
    {
        if (value == null || !Queue.Writer.TryWrite((value, clock()))) Queue.Writer.TryComplete();
    }
}
