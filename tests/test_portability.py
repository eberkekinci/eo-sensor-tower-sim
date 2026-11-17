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


CSV_CALLS = {"reader", "writer", "DictReader", "DictWriter"}


def _walk_scope(scope: ast.AST):
    """Nodes of one function (or module) body, without nested functions."""
    pending = list(ast.iter_child_nodes(scope))
    while pending:
        node = pending.pop()
        yield node
        if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            pending.extend(ast.iter_child_nodes(node))


def _is_open(node: ast.AST) -> bool:
    return isinstance(node, ast.Call) and (
        (isinstance(node.func, ast.Name) and node.func.id == "open")
        or (isinstance(node.func, ast.Attribute) and node.func.attr == "open"))


def csv_files_without_newline(tree: ast.AST) -> list[int]:
    """Lines where a csv reader/writer gets a file opened without newline=.

    The csv module writes its own \\r\\n row ends; without newline="" Windows text
    mode turns them into \\r\\r\\n, which reads back as a blank line per row.
    Handles are matched by name within each function body (or the module body).
    """
    lines = set()
    scopes = [node for node in ast.walk(tree)
              if isinstance(node, (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef))]
    for scope in scopes:
        opened: dict[str, list[ast.Call]] = {}
        for node in _walk_scope(scope):
            if isinstance(node, (ast.With, ast.AsyncWith)):
                for item in node.items:
                    if item.optional_vars is not None and _is_open(item.context_expr):
                        opened.setdefault(ast.unparse(item.optional_vars), []).append(item.context_expr)
            elif isinstance(node, ast.Assign) and len(node.targets) == 1 and _is_open(node.value):
                opened.setdefault(ast.unparse(node.targets[0]), []).append(node.value)
        for node in _walk_scope(scope):
            if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and isinstance(node.func.value, ast.Name) and node.func.value.id == "csv"
                    and node.func.attr in CSV_CALLS and node.args):
                continue
            handle = node.args[0]
            sources = [handle] if _is_open(handle) else opened.get(ast.unparse(handle), [])
            if any(not any(keyword.arg == "newline" for keyword in call.keywords) for call in sources):
                lines.add(node.lineno)
    return sorted(lines)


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


    def test_csv_files_are_opened_with_newline_disabled(self):
        offenders = []
        for directory in CODE:
            for path in sorted((ROOT / directory).rglob("*.py")):
                relative = path.relative_to(ROOT)
                if any(part.startswith(".") or part == "__pycache__" for part in relative.parts):
                    continue
                tree = ast.parse(path.read_text(encoding="utf-8"), str(relative))
                offenders += [f"{relative.as_posix()}:{line}" for line in csv_files_without_newline(tree)]
        self.assertEqual(offenders, [], 'open csv files with newline="" (Windows doubles the row ends)')

    def test_the_checker_recognizes_csv_files_without_newline(self):
        def flagged(source: str) -> bool:
            return bool(csv_files_without_newline(ast.parse(source)))
        self.assertTrue(flagged("with path.open('w', encoding='utf-8') as f:\n    csv.writer(f)"))
        self.assertTrue(flagged("def f():\n    self.h = open(p, 'w', encoding='utf-8')\n    w = csv.DictWriter(self.h, fields)"))
        self.assertTrue(flagged("csv.reader(open(p, encoding='utf-8'))"))
        self.assertFalse(flagged("with path.open('w', encoding='utf-8', newline='') as f:\n    csv.writer(f)"))
        self.assertFalse(flagged("def f(handle):\n    csv.reader(handle)"))
        self.assertFalse(flagged("with path.open(encoding='utf-8') as f:\n    f.read()"))
        # The same name in another function is a different handle.
        self.assertFalse(flagged("def a():\n    with p.open('w', encoding='utf-8') as h:\n        h.write('x')\n"
                                 "def b():\n    with p.open(encoding='utf-8', newline='') as h:\n        csv.reader(h)"))

if __name__ == "__main__":
    unittest.main()
