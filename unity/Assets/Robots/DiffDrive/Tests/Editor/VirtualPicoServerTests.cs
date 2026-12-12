// VirtualPicoServer の EditMode テスト（ループバック TCP、実時間で数秒かかる）。
// 期待値は diff-drive-robot の tools/mock_pico/tests/test_server.py の要点に合わせている。
using System;
using System.Collections.Generic;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class VirtualPicoServerTests
    {
        VirtualPicoCore core;
        VirtualPicoServer server;
        readonly List<string> logs = new List<string>();

        [SetUp]
        public void SetUp()
        {
            core = new VirtualPicoCore(new VirtualPicoWheelModel(), new VirtualPicoBody(), 0.0);
            server = new VirtualPicoServer(core, "127.0.0.1", 0, msg => { lock (logs) logs.Add(msg); });
            server.Start();
            Assert.Greater(server.Port, 0);
        }

        [TearDown]
        public void TearDown()
        {
            server.Stop();
        }

        static bool WaitFor(Func<bool> cond, double timeoutSec = 2.0)
        {
            var start = DateTime.UtcNow;
            while ((DateTime.UtcNow - start).TotalSeconds < timeoutSec)
            {
                if (cond()) return true;
                Thread.Sleep(5);
            }
            return cond();
        }

        sealed class LineReader
        {
            public readonly List<string> Lines = new List<string>();
            string rest = "";

            public void Feed(string chunk)
            {
                rest += chunk;
                int idx;
                while ((idx = rest.IndexOf('\n')) >= 0)
                {
                    Lines.Add(rest.Substring(0, idx));
                    rest = rest.Substring(idx + 1);
                }
            }

            public int CountPrefix(string prefix)
            {
                int n = 0;
                foreach (string line in Lines) if (line.StartsWith(prefix)) n++;
                return n;
            }
        }

        static string ReadAvailable(TcpClient client, LineReader reader)
        {
            var buf = new byte[4096];
            while (client.Available > 0)
            {
                int n = client.Client.Receive(buf);
                if (n == 0) return "eof";
                reader.Feed(Encoding.ASCII.GetString(buf, 0, n));
            }
            return "";
        }

        [Test]
        public void Loopback_EncAndImu_ReplaceAndWatchdogStop()
        {
            var reader = new LineReader();
            var client = new TcpClient();
            client.Connect("127.0.0.1", server.Port);
            try
            {
                // VEL を 100 ms ごとに送りながら 1.2 秒ぶん読む
                var start = DateTime.UtcNow;
                double nextSend = 0.0;
                while ((DateTime.UtcNow - start).TotalSeconds < 1.2)
                {
                    double elapsed = (DateTime.UtcNow - start).TotalSeconds;
                    if (elapsed >= nextSend)
                    {
                        byte[] vel = Encoding.ASCII.GetBytes("VEL 100 100\n");
                        client.Client.Send(vel);
                        nextSend += 0.1;
                    }
                    ReadAvailable(client, reader);
                    Thread.Sleep(5);
                }
                Assert.GreaterOrEqual(reader.CountPrefix("ENC "), 5, "ENC 行が届くこと");
                Assert.GreaterOrEqual(reader.CountPrefix("IMU "), 5, "IMU 行が届くこと");
                Assert.IsTrue(WaitFor(() => { lock (logs) return logs.Exists(x => x.StartsWith("connect")); }),
                    "connect イベントがログに出ること");

                // 新しい接続が来たら、前の接続は切れる（FR-M-1）
                var client2 = new TcpClient();
                client2.Connect("127.0.0.1", server.Port);
                try
                {
                    Assert.IsTrue(WaitFor(() =>
                    {
                        try
                        {
                            var buf = new byte[256];
                            if (client.Client.Poll(0, SelectMode.SelectRead) && client.Client.Receive(buf) == 0)
                                return true;
                        }
                        catch (SocketException) { return true; }
                        return false;
                    }), "前の接続が閉じること");

                    // 2 本目からも行が届く
                    var reader2 = new LineReader();
                    Assert.IsTrue(WaitFor(() =>
                    {
                        ReadAvailable(client2, reader2);
                        return reader2.CountPrefix("IMU ") >= 1;
                    }), "2 本目でも IMU 行が届くこと");

                    // 2 本目から VEL を送ると車輪が回る
                    byte[] vel2 = Encoding.ASCII.GetBytes("VEL 100 100\n");
                    var start2 = DateTime.UtcNow;
                    while ((DateTime.UtcNow - start2).TotalSeconds < 0.5)
                    {
                        client2.Client.Send(vel2);
                        ReadAvailable(client2, reader2);
                        Thread.Sleep(100);
                    }
                    Assert.IsTrue(WaitFor(() =>
                    {
                        lock (core.SyncRoot) return core.Wheel.OmegaLeft > 0.0;
                    }), "2 本目の VEL で車輪が回ること");
                }
                finally
                {
                    client2.Close();
                }

                // 切断後はウォッチドッグで車輪が止まる（FR-M-5/10）
                Assert.IsTrue(WaitFor(() =>
                {
                    double ol, orr;
                    lock (core.SyncRoot) { ol = core.Wheel.OmegaLeft; orr = core.Wheel.OmegaRight; }
                    return ol == 0.0 && orr == 0.0;
                }, 2.0), "切断後にウォッチドッグで止まること");
            }
            finally
            {
                client.Close();
            }
        }

        [Test]
        public void Stop_ZeroesWheelImmediately()
        {
            var client = new TcpClient();
            client.Connect("127.0.0.1", server.Port);
            try
            {
                byte[] vel = Encoding.ASCII.GetBytes("VEL 200 200\n");
                var start = DateTime.UtcNow;
                while ((DateTime.UtcNow - start).TotalSeconds < 0.6)
                {
                    client.Client.Send(vel);
                    Thread.Sleep(100);
                }
                Assert.IsTrue(WaitFor(() =>
                {
                    lock (core.SyncRoot) return core.Wheel.OmegaLeft > 0.0;
                }), "車輪が回っていること");
            }
            finally
            {
                client.Close();
            }
            server.Stop();
            lock (core.SyncRoot)
            {
                Assert.AreEqual(0.0, core.Wheel.OmegaLeft);
                Assert.AreEqual(0, core.TargetLeft);
            }
        }
    }

    public class VirtualPicoServerFailureTests
    {
        static bool WaitFor(Func<bool> cond, double timeoutSec = 2.0)
        {
            var start = DateTime.UtcNow;
            while ((DateTime.UtcNow - start).TotalSeconds < timeoutSec)
            {
                if (cond()) return true;
                Thread.Sleep(5);
            }
            return cond();
        }

        [Test]
        public void LogCallbackThrows_ServerStopsAndWheelsAreForcedStopped()
        {
            // ログコールバックの例外でサーバスレッドが死んでも、IsRunning が落ち、
            // 車輪が即時停止すること（ウォッチドッグは Tick が止まると効かないため、
            // 終了処理側で ForceStop する必要がある）。
            var core = new VirtualPicoCore(new VirtualPicoWheelModel(), new VirtualPicoBody(), 0.0);
            var server = new VirtualPicoServer(core, "127.0.0.1", 0, msg =>
            {
                if (msg.StartsWith("invalid_line")) throw new InvalidOperationException("log failure");
            });
            server.Start();
            try
            {
                var client = new TcpClient();
                client.Connect("127.0.0.1", server.Port);
                try
                {
                    byte[] vel = Encoding.ASCII.GetBytes("VEL 200 200\n");
                    var start = DateTime.UtcNow;
                    while ((DateTime.UtcNow - start).TotalSeconds < 0.6)
                    {
                        client.Client.Send(vel);
                        Thread.Sleep(100);
                    }
                    Assert.IsTrue(WaitFor(() =>
                    {
                        lock (core.SyncRoot) return core.Wheel.OmegaLeft > 0.0;
                    }), "車輪が回っていること");

                    // 不正な行 → invalid_line イベント → ログコールバックが例外を投げる
                    client.Client.Send(Encoding.ASCII.GetBytes("BOGUS\n"));

                    Assert.IsTrue(WaitFor(() => !server.IsRunning),
                        "異常終了で IsRunning が false になること");
                    lock (core.SyncRoot)
                    {
                        Assert.AreEqual(0.0, core.Wheel.OmegaLeft, "異常終了時に車輪が即時停止すること");
                        Assert.AreEqual(0.0, core.Wheel.OmegaRight);
                        Assert.AreEqual(0, core.TargetLeft);
                        Assert.AreEqual(0, core.TargetRight);
                    }
                }
                finally
                {
                    client.Close();
                }
            }
            finally
            {
                server.Stop();
            }
        }
    }
}
