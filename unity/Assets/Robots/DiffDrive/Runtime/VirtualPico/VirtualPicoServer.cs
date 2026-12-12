// 仮想 Pico の TCP サーバ（UnityEngine に依存しない。待ち受けは TcpListener）。
// 仕様の正は diff-drive-robot の tools/mock_pico/mock_pico.py の Server。
// 同時に相手は 1 つだけ。新しい接続が来たら前の接続と入れ替える（FR-M-1）。
// 切断しても車輪はすぐには止めず、コア側のウォッチドッグに任せる（FR-M-5）。
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

namespace Robots.DiffDrive
{
    public sealed class VirtualPicoServer
    {
        /// <summary>未送信バイトがこれを越えたら、読み切れていない相手として切断する。</summary>
        public const int MaxOutBufferBytes = 64 * 1024;

        readonly VirtualPicoCore core;
        readonly string host;
        readonly int requestedPort;
        readonly Action<string> log;
        readonly Func<double> clock;
        readonly List<byte> outbuf = new List<byte>();
        readonly byte[] recvBuffer = new byte[4096];

        TcpListener listener;
        TcpClient client;
        Thread thread;
        volatile bool running;

        /// <param name="clock">単調時計 [s]。null なら Stopwatch から作る
        /// （起点はこのサーバを作った時刻。コアの時刻 0 とそろえること）。</param>
        public VirtualPicoServer(VirtualPicoCore core, string host, int port,
            Action<string> log = null, Func<double> clock = null)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            this.host = string.IsNullOrEmpty(host) ? "0.0.0.0" : host;
            requestedPort = port;
            this.log = log;
            if (clock != null)
            {
                this.clock = clock;
            }
            else
            {
                long epoch = Stopwatch.GetTimestamp();
                this.clock = () => (Stopwatch.GetTimestamp() - epoch) / (double)Stopwatch.Frequency;
            }
        }

        /// <summary>実際に待ち受けているポート。Start 前は 0。</summary>
        public int Port { get; private set; }

        public bool IsRunning => running;
        public bool ClientConnected => client != null;

        public void Start()
        {
            if (running) return;
            IPAddress address = host == "0.0.0.0" ? IPAddress.Any
                : host == "127.0.0.1" ? IPAddress.Loopback
                : IPAddress.Parse(host);
            listener = new TcpListener(address, requestedPort);
            listener.Server.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.ReuseAddress, true);
            listener.Start(4);
            Port = ((IPEndPoint)listener.LocalEndpoint).Port;
            running = true;
            thread = new Thread(ServeLoop) { IsBackground = true, Name = "VirtualPicoServer" };
            thread.Start();
        }

        /// <summary>停止を頼む。待ち受けと接続を閉じ、車輪はコア側で即時停止させる。</summary>
        public void Stop()
        {
            if (!running && thread == null) return;
            running = false;
            if (thread != null)
            {
                thread.Join(2000);
                thread = null;
            }
            lock (core.SyncRoot)
            {
                core.ForceStop();
            }
        }

        /// <summary>コアを初期状態に戻す（/sim/reset 用）。周期時計はサーバの時計で合わせ直す。</summary>
        public void ResetCore()
        {
            lock (core.SyncRoot)
            {
                core.Reset(clock());
            }
        }

        void AddEvent(double now, string name, string detail)
        {
            lock (core.SyncRoot)
            {
                core.Events.Add(new VirtualPicoEvent(now, name, detail));
            }
        }

        void Drop(string reason)
        {
            if (client == null) return;
            try { client.Close(); } catch { /* 閉じるときの例外は無視する */ }
            client = null;
            outbuf.Clear();
            AddEvent(clock(), "disconnect", reason);
        }

        void AcceptNew(double now)
        {
            TcpClient conn = listener.AcceptTcpClient();
            Drop("replaced");
            conn.NoDelay = true;
            conn.Client.Blocking = false;
            client = conn;
            var peer = conn.Client.RemoteEndPoint as IPEndPoint;
            lock (core.SyncRoot)
            {
                core.OnConnect();
                core.Events.Add(new VirtualPicoEvent(now, "connect",
                    peer != null ? peer.Address + ":" + peer.Port : "unknown"));
            }
        }

        void ReceiveAvailable(double now)
        {
            int n;
            try
            {
                n = client.Client.Receive(recvBuffer);
            }
            catch (SocketException e)
            {
                if (e.SocketErrorCode == SocketError.WouldBlock) return;
                Drop("eof");
                return;
            }
            catch (ObjectDisposedException)
            {
                Drop("eof");
                return;
            }
            if (n > 0)
            {
                lock (core.SyncRoot)
                {
                    core.OnRx(recvBuffer, n, now);
                }
            }
            else
            {
                Drop("eof");
            }
        }

        void Flush()
        {
            if (client == null || outbuf.Count == 0) return;
            int sent;
            try
            {
                sent = client.Client.Send(outbuf.ToArray());
            }
            catch (SocketException e)
            {
                if (e.SocketErrorCode == SocketError.WouldBlock) return;
                Drop("send_error");
                return;
            }
            catch (ObjectDisposedException)
            {
                Drop("send_error");
                return;
            }
            if (sent > 0) outbuf.RemoveRange(0, sent);
        }

        void DrainEvents()
        {
            if (log == null) 
            {
                lock (core.SyncRoot) core.Events.Clear();
                return;
            }
            List<VirtualPicoEvent> drained = null;
            lock (core.SyncRoot)
            {
                if (core.Events.Count > 0)
                {
                    drained = new List<VirtualPicoEvent>(core.Events);
                    core.Events.Clear();
                }
            }
            if (drained == null) return;
            foreach (VirtualPicoEvent e in drained) log(e.ToString());
        }

        void ServeLoop()
        {
            try
            {
                while (running)
                {
                    double now = clock();
                    if (listener.Pending()) AcceptNew(now);
                    if (client != null && client.Available > 0) ReceiveAvailable(now);
                    List<string> lines;
                    lock (core.SyncRoot)
                    {
                        lines = core.Tick(now);
                    }
                    if (client != null && lines.Count > 0)
                    {
                        outbuf.AddRange(Encoding.ASCII.GetBytes(string.Concat(lines)));
                        if (outbuf.Count > MaxOutBufferBytes) Drop("slow_client");
                    }
                    if (client != null) Flush();
                    DrainEvents();
                    Thread.Sleep(2);
                }
            }
            catch (Exception e)
            {
                // ループ内の例外（ログコールバックの例外を含む）でこのスレッドが
                // 死んでも、車輪だけが回り続ける状態にしない。終了処理は finally で行う。
                try { AddEvent(clock(), "server_error", e.GetType().Name); }
                catch { /* 記録できなくても終了処理は続ける */ }
            }
            finally
            {
                // 正常終了・異常終了のどちらでも、IsRunning を落として車輪を即時停止する。
                // これをしないと Behaviour 側が最後の指令を送り続け、Tick が止まるため
                // ウォッチドッグも効かなくなる。
                running = false;
                lock (core.SyncRoot)
                {
                    core.ForceStop();
                }
                Drop("shutdown");
                if (listener != null)
                {
                    try { listener.Stop(); } catch { /* 同上 */ }
                    listener = null;
                }
                try { DrainEvents(); }
                catch { /* ログ側の例外で終了処理を止めない */ }
            }
        }
    }
}
