using System;
using System.Net;
using System.Net.Sockets;
using System.Text;

namespace MOSAIC.Models.Elastography;

/// <summary>
/// UDP link to the vibrator switch of the wearable board (sweep firmware, FSR_Shaker_Sweep_ESP32, since 2026-12-01).
/// The firmware takes one text per datagram on port 50601, trims it, lower-cases it and switches the vibrator only on
/// the exact words start / on and stop / off; any other text changes nothing. Every datagram is answered to the
/// sender with the state after it, "ok on" or "ok off". The board checks for commands every 20 ms and has no time
/// limit: the vibrator runs until it gets a stop. No MOSAIC dependency.
/// </summary>
public sealed class VibratorLink : IDisposable
{
    public const string Start = "start";
    public const string Stop = "stop";
    public const string Status = "status";

    private readonly UdpClient _udp;
    private readonly int _tries;
    private readonly byte[] _buffer = new byte[64];

    public VibratorLink(string host, int port, int timeoutMs = 300, int tries = 5)
    {
        Host = host;
        Port = port;
        _tries = Math.Max(1, tries);
        _udp = new UdpClient(AddressFamily.InterNetwork);
        _udp.Client.ReceiveTimeout = Math.Max(1, timeoutMs);
        if (OperatingSystem.IsWindows())
        {
            // Windows reports an ICMP "port unreachable" as a reset on the next receive and then keeps failing;
            // switch that off so a board that was not there yet does not break the link.
            const int SIO_UDP_CONNRESET = -1744830452;
            try { _udp.Client.IOControl(SIO_UDP_CONNRESET, new byte[] { 0 }, null); }
            catch (Exception) { }
        }
        _udp.Connect(host, port);
    }

    public string Host { get; }
    public int Port { get; }

    /// <summary>The last reply text, or null if the last <see cref="Send"/> got none.</summary>
    public string? LastReply { get; private set; }

    /// <summary>
    /// Sends <paramref name="word"/> (start, stop or status) until the board replies, at most the number of tries
    /// given to the constructor. Returns the state the board reports (true on, false off) or null without a reply.
    /// </summary>
    public bool? Send(string word)
    {
        var data = Encoding.ASCII.GetBytes(word);
        LastReply = null;
        for (int i = 0; i < _tries; i++)
        {
            Drain();
            try
            {
                _udp.Client.Send(data);
                int n = _udp.Client.Receive(_buffer);
                LastReply = Encoding.ASCII.GetString(_buffer, 0, n).Trim();
                var state = ParseReply(LastReply);
                if (state is not null)
                    return state;
            }
            catch (SocketException)
            {
                // timeout, or nobody listening at the address: try again
            }
        }
        return null;
    }

    /// <summary>"ok on" -> true, "ok off" -> false, anything else -> null.</summary>
    public static bool? ParseReply(string? text) => text?.Trim().ToLowerInvariant() switch
    {
        "ok on" => true,
        "ok off" => false,
        _ => null,
    };

    /// <summary>The command word for a requested state.</summary>
    public static string Word(bool on) => on ? Start : Stop;

    private void Drain()
    {
        // late replies of an earlier try would otherwise be read as the answer to this one
        try
        {
            while (_udp.Available > 0)
                _udp.Client.Receive(_buffer);
        }
        catch (SocketException) { }
    }

    public void Dispose() => _udp.Dispose();
}
