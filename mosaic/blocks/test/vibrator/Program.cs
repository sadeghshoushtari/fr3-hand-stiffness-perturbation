using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using MOSAIC.Models.Elastography;

// Checks VibratorLink against FakeBoard, which follows the command handler of FSR_Shaker_Sweep_ESP32 (2026-12-01):
// one datagram per command, at most 15 characters, trimmed and lower-cased; start/on switch on, stop/off switch off,
// anything else changes nothing; every datagram is answered to the sender with "ok on" / "ok off"; commands are
// checked every 20 ms; off at power-up.
int fails = 0;
void Check(bool ok, string what)
{
    Console.WriteLine($"{(ok ? "PASS" : "FAIL")}  {what}");
    if (!ok) fails++;
}

Check(VibratorLink.ParseReply("ok on") == true && VibratorLink.ParseReply(" ok off\n") == false
      && VibratorLink.ParseReply("drive on") is null && VibratorLink.ParseReply(null) is null, "reply parsing");
Check(VibratorLink.Word(true) == "start" && VibratorLink.Word(false) == "stop", "command words");

using (var board = new FakeBoard())
using (var link = new VibratorLink("127.0.0.1", board.Port))
{
    Check(link.Send(VibratorLink.Status) == false && !board.On, "status at power-up: off, nothing switched");
    Check(link.Send(VibratorLink.Start) == true && board.On, "start: on, reply \"ok on\"");
    Check(link.Send(VibratorLink.Status) == true && board.On, "status while on: on, still on");
    Check(link.Send("ALL1off") == true && board.On, "CommandSender text ALL1off: ignored, still on");
    Check(link.Send(VibratorLink.Stop) == false && !board.On, "stop: off, reply \"ok off\"");
    Check(link.Send("ALL1on") == false && !board.On, "CommandSender text ALL1on: ignored, still off");
    Check(link.Send(VibratorLink.Start) == true && board.On, "start again: on");
    board.Toggle();  // BOOT button
    Check(link.Send(VibratorLink.Status) == false, "BOOT pressed on the board: status reports off");
    Check(board.Received.Count == 8, $"one datagram per command when the board answers: 8 commands ({board.Received.Count})");
}

using (var board = new FakeBoard(silent: true))
using (var link = new VibratorLink("127.0.0.1", board.Port, timeoutMs: 200, tries: 4))
{
    var sw = Stopwatch.StartNew();
    var r = link.Send(VibratorLink.Stop);
    sw.Stop();
    Check(r is null && link.LastReply is null, "silent board: no state");
    Check(board.Received.Count == 4, $"silent board: the command sent once per try ({board.Received.Count} of 4)");
    Check(sw.ElapsedMilliseconds is > 700 and < 1500, $"silent board: gives up after tries x timeout ({sw.ElapsedMilliseconds} ms)");
}

int freePort;
using (var probe = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
    freePort = ((IPEndPoint)probe.Client.LocalEndPoint!).Port;
using (var link = new VibratorLink("127.0.0.1", freePort, timeoutMs: 200, tries: 3))
{
    var sw = Stopwatch.StartNew();
    Check(link.Send(VibratorLink.Status) is null, $"nobody listening: no state ({sw.ElapsedMilliseconds} ms)");
    using var board = new FakeBoard(port: freePort);
    Check(link.Send(VibratorLink.Start) == true && board.On, "board appears later on that port: the same link works");
}

using (var board = new FakeBoard(delayMs: 350))
using (var link = new VibratorLink("127.0.0.1", board.Port, timeoutMs: 200, tries: 5))
{
    Check(link.Send(VibratorLink.Start) == true && board.On, "slow board (reply after 350 ms, timeout 200 ms): start confirmed");
    Thread.Sleep(800);  // late replies of the extra tries arrive now
    Check(link.Send(VibratorLink.Stop) == false && !board.On, "late replies of the start are not taken as the reply to the stop");
}

Console.WriteLine(fails == 0 ? "ALL PASS" : $"{fails} FAILED");
return fails == 0 ? 0 : 1;

sealed class FakeBoard : IDisposable
{
    private readonly UdpClient _udp;
    private readonly Thread _thread;
    private readonly bool _silent;
    private readonly int _delayMs;
    private volatile bool _stop;
    private volatile bool _on;

    public FakeBoard(bool silent = false, int port = 0, int delayMs = 0)
    {
        _silent = silent;
        _delayMs = delayMs;
        _udp = new UdpClient(new IPEndPoint(IPAddress.Loopback, port));
        _udp.Client.ReceiveTimeout = 50;
        Port = ((IPEndPoint)_udp.Client.LocalEndPoint!).Port;
        _thread = new Thread(Run) { IsBackground = true };
        _thread.Start();
    }

    public int Port { get; }
    public bool On => _on;
    public List<string> Received { get; } = new();

    public void Toggle() => _on = !_on;

    private void Run()
    {
        while (!_stop)
        {
            Thread.Sleep(20);  // the firmware checks its command port every 20 ms
            try
            {
                var from = new IPEndPoint(IPAddress.Any, 0);
                var data = _udp.Receive(ref from);
                var text = Encoding.ASCII.GetString(data, 0, Math.Min(data.Length, 15)).Trim().ToLowerInvariant();
                lock (Received) Received.Add(text);
                if (text is "start" or "on") _on = true;
                else if (text is "stop" or "off") _on = false;
                if (_silent) continue;
                var reply = Encoding.ASCII.GetBytes(_on ? "ok on" : "ok off");
                if (_delayMs > 0)
                {
                    var to = from;
                    new Thread(() => { Thread.Sleep(_delayMs); try { _udp.Send(reply, reply.Length, to); } catch (Exception) { } })
                        { IsBackground = true }.Start();
                }
                else
                {
                    _udp.Send(reply, reply.Length, from);
                }
            }
            catch (SocketException) { }
            catch (ObjectDisposedException) { return; }
        }
    }

    public void Dispose()
    {
        _stop = true;
        _thread.Join(500);
        _udp.Dispose();
    }
}
