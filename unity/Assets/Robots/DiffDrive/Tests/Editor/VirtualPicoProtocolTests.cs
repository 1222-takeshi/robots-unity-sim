// VirtualPicoProtocol の EditMode テスト（Window > General > Test Runner、または -runTests -testPlatform EditMode）。
// ケースは diff-drive-robot の tools/mock_pico/tests/test_protocol.py（ファームウェアの
// test_protocol.cpp と同じケースを含む）に合わせている。
using System.Collections.Generic;
using System.Text;
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    static class Bytes
    {
        public static byte[] Of(string s) { return Encoding.ASCII.GetBytes(s); }
    }

    public class VirtualPicoVelParserTests
    {
        [Test]
        public void Valid()
        {
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL 200 200"), out int l, out int r));
            Assert.AreEqual((200, 200), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL -100 -100"), out l, out r));
            Assert.AreEqual((-100, -100), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL -100 100"), out l, out r));
            Assert.AreEqual((-100, 100), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL 0 0"), out l, out r));
            Assert.AreEqual((0, 0), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL 255 -255"), out l, out r));
            Assert.AreEqual((255, -255), (l, r));
        }

        [Test]
        public void Invalid()
        {
            foreach (string s in new[] { "VEL 256 0", "VEL 0 -256", "STOP 0 0", "", "VEL 100", "VEL abc def" })
                Assert.IsFalse(VirtualPicoVelParser.TryParse(Bytes.Of(s), out _, out _), s);
            Assert.IsFalse(VirtualPicoVelParser.TryParse((byte[])null, out _, out _));
        }

        [Test]
        public void StrtolAccepted()
        {
            // strtol の読み方: 空白を飛ばす、3 つ目の数値は見ない、後ろの文字は見ない
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL  +10 \t-20"), out int l, out int r));
            Assert.AreEqual((10, -20), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL 1 2 3"), out l, out r));
            Assert.AreEqual((1, 2), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL 10 20abc"), out l, out r));
            Assert.AreEqual((10, 20), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(Bytes.Of("VEL 10-20"), out l, out r));
            Assert.AreEqual((10, -20), (l, r));
            Assert.IsTrue(VirtualPicoVelParser.TryParse("VEL 5 6", out l, out r));
            Assert.AreEqual((5, 6), (l, r));
        }

        [Test]
        public void StrtolRejected()
        {
            foreach (string s in new[]
            {
                "VEL 300 0", "VEL 10", "VEL 1.5 2", "VEL 10abc 20", " VEL 10 10", "FOO",
                "vel 1 2", "VEL", "VEL - 5 5", "VEL 99999999999999999999 0",
            })
                Assert.IsFalse(VirtualPicoVelParser.TryParse(Bytes.Of(s), out _, out _), s);
            // NUL の後ろは C 文字列として見えない
            Assert.IsFalse(VirtualPicoVelParser.TryParse(
                new byte[] { (byte)'V', (byte)'E', (byte)'L', (byte)' ', 0, (byte)'1', (byte)' ', (byte)'2' },
                out _, out _));
        }
    }

    public class VirtualPicoLineSplitterTests
    {
        static List<string> AsStrings(List<byte[]> lines)
        {
            var outLines = new List<string>();
            foreach (byte[] line in lines) outLines.Add(Encoding.ASCII.GetString(line));
            return outLines;
        }

        [Test]
        public void CrLfAndEmptyLines()
        {
            var s = new VirtualPicoLineSplitter();
            var lines = AsStrings(s.Feed(Bytes.Of("VEL 1 1\r\nVEL 2 2\r\r\n\nVEL 3 3\r")));
            Assert.AreEqual(new[] { "VEL 1 1", "VEL 2 2", "VEL 3 3" }, lines.ToArray());
        }

        [Test]
        public void OneByteAtATime()
        {
            var s = new VirtualPicoLineSplitter();
            var outLines = new List<string>();
            foreach (byte b in Bytes.Of("VEL 10 20\n"))
                outLines.AddRange(AsStrings(s.Feed(new[] { b })));
            Assert.AreEqual(new[] { "VEL 10 20" }, outLines.ToArray());
        }

        [Test]
        public void PartialLineIsKept()
        {
            var s = new VirtualPicoLineSplitter();
            Assert.IsEmpty(s.Feed(Bytes.Of("VEL 1")));
            Assert.AreEqual(new[] { "VEL 10 20" }, AsStrings(s.Feed(Bytes.Of("0 20\nVEL"))).ToArray());
        }

        [Test]
        public void LongLineIsTruncatedNotDropped()
        {
            string line = "VEL 50 50 " + new string('x', 80);
            var outLines = new VirtualPicoLineSplitter().Feed(Bytes.Of(line + "\n"));
            Assert.AreEqual(1, outLines.Count);
            Assert.AreEqual(VirtualPicoLineSplitter.LineMax, outLines[0].Length);
            Assert.AreEqual(line.Substring(0, VirtualPicoLineSplitter.LineMax), Encoding.ASCII.GetString(outLines[0]));
            Assert.IsTrue(VirtualPicoVelParser.TryParse(outLines[0], out int l, out int r));
            Assert.AreEqual((50, 50), (l, r));
        }
    }

    public class VirtualPicoFormatTests
    {
        [Test]
        public void WrapYawDeg_NegativeZeroIsNormalized()
        {
            // (-0.005, 0) の範囲は Python の round(x, 2) % 360.0 で +0.0 になる。
            // C# の % は -0.0 を返すため、そのままだと '-0.00' と整形されてしまう。
            foreach (double yaw in new[] { -0.001, -0.0049, -360.0, -0.0, 0.0 })
            {
                double wrapped = VirtualPicoFormat.WrapYawDeg(yaw);
                Assert.AreEqual("0.00", VirtualPicoFormat.F2(wrapped), "yaw=" + yaw);
            }
            string line = VirtualPicoFormat.ImuLine(VirtualPicoFormat.WrapYawDeg(-0.001), 0.0);
            Assert.IsTrue(line.StartsWith("IMU 0.00 "), line);
        }

        [Test]
        public void WrapYawDeg_RangeAndRounding()
        {
            Assert.AreEqual("359.99", VirtualPicoFormat.F2(VirtualPicoFormat.WrapYawDeg(-0.01)));
            Assert.AreEqual("0.00", VirtualPicoFormat.F2(VirtualPicoFormat.WrapYawDeg(359.999)));
            Assert.AreEqual("180.00", VirtualPicoFormat.F2(VirtualPicoFormat.WrapYawDeg(180.0)));
            Assert.AreEqual("90.00", VirtualPicoFormat.F2(VirtualPicoFormat.WrapYawDeg(450.0)));
        }
    }

    public class VirtualPicoVelCommandTests
    {
        [Test]
        public void ValidThenInvalid()
        {
            // FR-M-7: 無効な行は目標を変えず、ウォッチドッグも更新しない
            var cmd = new VirtualPicoVelCommand();
            Assert.IsTrue(cmd.Apply(Bytes.Of("VEL 100 -100"), 1.0));
            Assert.IsFalse(cmd.Apply(Bytes.Of("VEL 300 0"), 2.0));
            Assert.AreEqual(100, cmd.Left);
            Assert.AreEqual(-100, cmd.Right);
            Assert.AreEqual(1.0, cmd.LastValidTime.Value);
        }
    }
}
