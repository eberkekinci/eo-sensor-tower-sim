"""report.html: one self-contained page with the verdict, findings and charts.

`write_report(path, document, charts)` inlines the vendored Apache ECharts
(third_party/echarts/echarts.min.js under the project root), the findings
document and the chart data (charts.py) as JSON, and the page's own CSS and
script (report_template.py). The file references nothing outside itself, so it
opens offline in any modern browser.
"""
from __future__ import annotations

import html
import json
import re
from pathlib import Path
from typing import Any, Mapping

from . import report_template

ECHARTS_RELATIVE = Path("third_party") / "echarts" / "echarts.min.js"
REPORT_NAME = "report.html"


class ReportUnavailable(RuntimeError):
    """The vendored ECharts file is missing, so no report can be written."""


def echarts_path() -> Path:
    from eo_runtime.paths import project_root
    return project_root() / ECHARTS_RELATIVE


def embed_json(payload: Any) -> str:
    """JSON safe inside <script type="application/json">: no '<', '>' or '&' can
    end the element or start markup (they become \\u escapes)."""
    text = json.dumps(payload, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
    return text.replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")


def embed_script(code: str) -> str:
    """Script text safe inside <script>: a literal '</script' would end it early."""
    return re.sub(r"</(script)", r"<\\/\1", code, flags=re.IGNORECASE)


def render_report(document: Mapping[str, Any], charts: Mapping[str, Any], echarts_js: str) -> str:
    name = Path(str(document["run"].get("run_dir", "run"))).name
    fills = {
        "TITLE": html.escape(f"Tracking report: {name}"),
        "CSS": report_template.CSS,
        "DATA": embed_json({"findings": document, "charts": charts}),
        "ECHARTS": embed_script(echarts_js),
        "APP": embed_script(report_template.APP),
    }
    # One pass, so no inserted text is ever scanned for markers again.
    return re.sub(r"\{\{([A-Z]+)\}\}", lambda m: fills[m.group(1)], report_template.PAGE)


def write_report(path: Path, document: Mapping[str, Any], charts: Mapping[str, Any]) -> int:
    """Write report.html; returns its size in bytes."""
    source = echarts_path()
    if not source.is_file():
        raise ReportUnavailable(f"{source} is missing (vendored Apache ECharts); report.html not written")
    text = render_report(document, charts, source.read_text(encoding="utf-8"))
    data = text.encode("utf-8")
    temporary = Path(path).with_suffix(".html.tmp")
    temporary.write_bytes(data)
    temporary.replace(path)
    return len(data)
