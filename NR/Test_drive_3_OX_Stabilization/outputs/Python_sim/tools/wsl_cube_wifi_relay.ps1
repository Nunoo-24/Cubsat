param(
    [string]$CubeAddress = "",
    [string]$CubeMacAddress = "1C-DB-D4-5C-4B-A4",
    [int]$CubePort = 5000,
    [int]$ListenPort = 15000
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($CubeAddress)) {
    $expectedMac = ($CubeMacAddress -replace "[-:]", "").ToLowerInvariant()
    $neighbor = Get-NetNeighbor -AddressFamily IPv4 |
        Where-Object {
            (($_.LinkLayerAddress -replace "[-:]", "").ToLowerInvariant() -eq $expectedMac) -and
            ($_.State -notin @("Unreachable", "Incomplete"))
        } |
        Select-Object -First 1
    if ($null -eq $neighbor) {
        throw "Cube MAC $CubeMacAddress has no reachable IPv4 neighbor entry. Supply -CubeAddress."
    }
    $CubeAddress = $neighbor.IPAddress
}

[void][System.Net.IPAddress]::Parse($CubeAddress)
if ($CubePort -lt 1 -or $CubePort -gt 65535 -or
    $ListenPort -lt 1024 -or $ListenPort -gt 65535) {
    throw "Ports must be in the TCP range; ListenPort must be at least 1024."
}

$source = @'
using System;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;

public static class WslCubeWifiRelay
{
    public static void Run(string cubeAddress, int cubePort, int listenPort)
    {
        var listener = new TcpListener(IPAddress.Loopback, listenPort);
        listener.Start();
        Console.WriteLine("Loopback-only Cube Wi-Fi relay: 127.0.0.1:" + listenPort +
            " -> " + cubeAddress + ":" + cubePort);
        Console.WriteLine("Press Ctrl+C to stop the relay.");

        while (true)
        {
            var local = listener.AcceptTcpClient();
            ThreadPool.QueueUserWorkItem(delegate(object state)
            {
                Handle((TcpClient)state, cubeAddress, cubePort);
            }, local);
        }
    }

    private static void Handle(TcpClient local, string cubeAddress, int cubePort)
    {
        var remote = new TcpClient();
        try
        {
            remote.Connect(cubeAddress, cubePort);
            var upstream = Task.Run(() => Pump(local.GetStream(), remote.GetStream()));
            var downstream = Task.Run(() => Pump(remote.GetStream(), local.GetStream()));
            Task.WaitAny(upstream, downstream);
        }
        catch (Exception error)
        {
            Console.WriteLine("Relay connection ended: " + error.GetType().Name);
        }
        finally
        {
            local.Close();
            remote.Close();
        }
    }

    private static void Pump(NetworkStream source, NetworkStream destination)
    {
        var buffer = new byte[8192];
        try
        {
            int count;
            while ((count = source.Read(buffer, 0, buffer.Length)) > 0)
                destination.Write(buffer, 0, count);
        }
        catch (System.IO.IOException) { }
        catch (ObjectDisposedException) { }
    }
}
'@

Add-Type -TypeDefinition $source
[WslCubeWifiRelay]::Run($CubeAddress, $CubePort, $ListenPort)
