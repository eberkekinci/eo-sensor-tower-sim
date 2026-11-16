"""Repository-wide checks that keep the code portable between Ubuntu and Windows."""
import ast
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
CODE = ("src", "controllers", "scripts", "tools", "examples", "example_apps", "tests")
# Module-level ``X.open`` calls that are not text-file opens.
NOT_TEXT_OPEN = {"tarfile", "gzip", "os", "webbrowser", "io", "zipfile", "bz2", "lzma", "codecs", "subprocess"}


def _mode(call: ast.Call, position: int) -> str:
    if len(call.args) > position and isinstance(call.args[position], ast.Constant):
        return str(call.args[position].value)
    for keyword in call.keywords:
        if keyword.arg == "mode" and isinstance(keyword.value, ast.Constant):
            return str(keyword.value.value)
    return "r"


def lacks_encoding(call: ast.Call) -> bool:
    """True for a text read/write that would use the locale encoding.

    Windows Python 3.12 defaults to cp1252, so UTF-8 project files (configs,
    docs, worlds) must name their encoding; Linux UTF-8 locales hide the bug.
    """
    if any(keyword.arg in ("encoding", None) for keyword in call.keywords):
        return False
    function = call.func
    if isinstance(function, ast.Attribute) and function.attr == "read_text":
        return not call.args  # a positional argument is the encoding (or a metadata filename)
    if isinstance(function, ast.Attribute) and function.attr == "write_text":
        return len(call.args) < 2
    if isinstance(function, ast.Name) and function.id == "open":
        return "b" not in _mode(call, 1)
    if isinstance(function, ast.Attribute) and function.attr == "open":
        receiver = function.value
        if isinstance(receiver, ast.Name) and receiver.id in NOT_TEXT_OPEN:
            return False
        file_like = (call.args and isinstance(call.args[0], ast.Constant)) or any(
            keyword.arg in ("mode", "newline", "buffering", "errors") for keyword in call.keywords)
        # A bare .open() is a file only on a path-like receiver (path / "x",
        # *path, *file); consumer.open() and similar are interface methods.
        name = (receiver.id if isinstance(receiver, ast.Name) else
                receiver.attr if isinstance(receiver, ast.Attribute) else "")
        path_like = isinstance(receiver, ast.BinOp) or any(word in name.lower() for word in ("path", "file"))
        return (file_like or path_like) and "b" not in _mode(call, 0)
    return False


class PortabilityTests(unittest.TestCase):
    def test_text_files_are_read_and_written_with_an_explicit_encoding(self):
        offenders = []
        for directory in CODE:
            for path in sorted((ROOT / directory).rglob("*.py")):
                relative = path.relative_to(ROOT)
                if any(part.startswith(".") or part == "__pycache__" for part in relative.parts):
                    continue
                tree = ast.parse(path.read_text(encoding="utf-8"), str(relative))
                offenders += [f"{relative.as_posix()}:{node.lineno}" for node in ast.walk(tree)
                              if isinstance(node, ast.Call) and lacks_encoding(node)]
        self.assertEqual(offenders, [], 'pass encoding="utf-8" (Windows defaults to cp1252)')

    def test_the_checker_recognizes_locale_dependent_calls(self):
        def flagged(source: str) -> bool:
            return lacks_encoding(ast.parse(source).body[0].value)
        self.assertTrue(flagged("path.read_text()"))
        self.assertTrue(flagged("path.write_text(data)"))
        self.assertTrue(flagged("open(name, 'w')"))
        self.assertTrue(flagged("path.open(newline='')"))
        self.assertFalse(flagged("path.read_text(encoding='utf-8')"))
        self.assertFalse(flagged("open(name, 'rb')"))
        self.assertFalse(flagged("path.open('xb')"))
        self.assertFalse(flagged("tarfile.open(fileobj=raw, mode='w|')"))
        self.assertFalse(flagged("distribution.read_text('direct_url.json')"))
        self.assertTrue(flagged("(root / 'x.csv').open()"))
        self.assertFalse(flagged("self.consumer.open()"))


if __name__ == "__main__":
    unittest.main()
