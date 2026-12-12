import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import public_gate as gate


class Gate(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=".")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.local = self.root / "local"
        self.env = dict(os.environ, PUBLIC_DENYLIST=str(self.local))

    def run_gate(self, *args, stdin="", fails=True):
        result = subprocess.run([sys.executable, gate.__file__, *args], cwd=self.root,
                                input=stdin, text=True, env=self.env, capture_output=True)
        self.assertEqual(result.returncode, int(fails), result.stderr)
        return result.stdout + result.stderr

    def test_patterns(self):
        rules = gate.patterns(self.local, True)
        for sample in ["10", "172.16", "192.168", "100.64", "100.127"]:
            self.assertIn("network", gate.matches(sample + (".1" if sample == "10" else "") + ".2.3", rules))
        for sample in ["127.0.0.1", "localhost", "test@example.org", "100.128.0.1"]:
            self.assertFalse(list(gate.matches(sample, rules)))
        for sample in ["/home/" + "sample", "/Users/" + "sample", "C:\\Users\\" + "sample",
                       "token=" + "x"*15, "ghp_" + "x"*30, "someone@" + "test.invalid",
                       "-----BEGIN " + "PRIVATE KEY-----"]:
            self.assertTrue(list(gate.matches(sample, rules)))
        self.assertTrue(gate.scan("new.fbx", b"text", rules))
        self.assertTrue(gate.scan("unknown", b"\0", rules))
        self.assertTrue(gate.scan("large", b"x" * (gate.LIMIT + 1), []))

    def test_text(self):
        (self.root / "body").write_text("synthetic.test\npattern123")
        self.assertIn("Missing", self.run_gate("text", "body"))
        self.run_gate("text", "body", "--allow-missing-denylist", fails=False)
        self.local.write_text("# comment\nsynthetic.test\nre:pattern[0-9]+")
        output = self.run_gate("text", "body")
        self.assertEqual(output.count("denylist"), 2)
        self.assertNotIn("synthetic", output)

    def test_history(self):
        def git(*args):
            return subprocess.check_output(["git", "-c", "user.name=Test", "-c",
                                            "user.email=test@example.org", *args], cwd=self.root).decode().strip()
        git("init", "-q")
        git("commit", "--allow-empty", "-qm", "base")
        base = git("rev-parse", "HEAD")
        self.local.write_text("synthetic")
        path = self.root / "file"
        path.write_text("synthetic")
        git("add", "file")
        self.assertIn("denylist", self.run_gate("staged"))
        git("commit", "-qm", "first")
        path.write_text("clean")
        git("commit", "-qam", "second")
        tip = git("rev-parse", "HEAD")
        self.assertIn("denylist", self.run_gate("range", base + "..HEAD"))
        for old in [base, "0"*40]:
            self.assertIn("denylist", self.run_gate("push", "origin", stdin=f"HEAD {tip} ref {old}\n"))
        self.run_gate("push", "origin", stdin=f"(delete) {'0'*40} ref {base}\n", fails=False)

    def test_installer(self):
        subprocess.run(["git", "init", "-q"], cwd=self.root, check=True)
        source = Path(gate.__file__).resolve().parent
        (self.root / "tools").mkdir()
        (self.root / "tools/ci").symlink_to(source)
        installer = source / "install_public_gate.sh"
        hook = self.root / ".git/hooks/pre-push"
        hook.write_text("existing")
        self.assertNotEqual(subprocess.run([installer], cwd=self.root, capture_output=True).returncode, 0)
        self.assertEqual(hook.read_text(), "existing")
        subprocess.run([installer, "--force"], cwd=self.root, check=True)
        self.assertEqual(hook.read_bytes(), (source / "pre-push").read_bytes())

    def test_redaction_and_exceptions(self):
        self.local.write_text("synthetic")
        (self.root / "synthetic").write_text("synthetic")
        subprocess.run(["git", "init", "-q"], cwd=self.root, check=True)
        subprocess.run(["git", "add", "synthetic"], cwd=self.root, check=True)
        output = self.run_gate("staged")
        self.assertNotIn("synthetic", output)
        self.assertIn("<filename>", output)
        allowed = {("model.stl", "asset", "old")}
        self.assertFalse(gate.scan("model.stl", b"\0", [], allowed, "old"))
        self.assertTrue(gate.scan("model.stl", b"\0", [], allowed, "new"))
        self.local.unlink()
        self.assertIn("Missing", self.run_gate("push", "origin"))
