import tempfile
import unittest
from pathlib import Path

import readme_freshness as readme


class Freshness(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(dir=".")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.config = dict(readme.CONFIG, sections={"layout": ["layout", "構成"]})
        self.write("ros2_ws/src/demo/package.xml", "<package><name>demo</name></package>")
        self.write("profiles/demo.yaml")
        self.write("unity/Assets/Robots/Robot/file")
        self.write("unity/Packages/local/package.json")
        self.write("unity/ProjectSettings/ProjectVersion.txt", "m_EditorVersion: 6000.0.1f1")
        self.write("docker/compose.yaml", "services:\n  demo:\n")
        self.write("tools/start.sh")
        common = "\nRobot `demo` `profiles/demo.yaml` `unity/Packages/local/` 6000.0.1f1\n"
        self.write("README.md", "## Project layout" + common + "[run](tools/start.sh)")
        self.write("docs/README.ja.md", "## 構成一覧" + common + "bash tools/start.sh")
        self.assertEqual(self.errors(), "")

    def write(self, name, content=""):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)

    def errors(self):
        return "\n".join(readme.check(self.root, self.config))

    def test_current(self):
        self.assertEqual(readme.check(), [])

    def test_inventory(self):
        self.write("ros2_ws/src/new/package.xml", "<package><name>new</name></package>")
        self.write("profiles/extra.yaml")
        self.write("unity/Assets/Robots/Extra/file")
        for name in ["new", "profiles/extra.yaml", "Extra"]:
            self.assertEqual(self.errors().count("undocumented " + name), 2)

    def test_paths(self):
        (self.root / "tools/start.sh").unlink()
        self.assertIn("broken link", self.errors())
        self.assertIn("missing path", self.errors())

    def test_sections(self):
        with (self.root / "docs/README.ja.md").open("a") as doc:
            doc.write("\n## Unknown\n")
        self.assertIn("unexpected section", self.errors())

    def test_commands(self):
        with (self.root / "README.md").open("a") as doc:
            doc.write("\nros2 launch missing run.launch.py\ndocker compose -f docker/compose.yaml exec ghost")
        self.assertIn("unknown package missing", self.errors())
        self.assertIn("missing path", self.errors())
        self.assertIn("unknown Compose service", self.errors())

    def test_pr(self):
        paths = ["ros2_ws/src/demo/package.xml"]
        self.assertTrue(readme.needs_update(paths))
        self.assertFalse(readme.needs_update(paths, exempt=True))
        self.assertFalse(readme.needs_update(paths + ["docs/README.ja.md"]))
        self.assertFalse(readme.needs_update(["tools/ci/test_readme_freshness.py"]))
