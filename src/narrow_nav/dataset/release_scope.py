"""Release scope statements (D01, P4.11, P4.12, D18-DEPLOY) for the release manifest and card.

The exporter (TASK 09.14) copies the scope file verbatim into the release manifest. A release
cannot be exported while any statement is pending.
"""

from __future__ import annotations

from hashlib import sha256
from pathlib import Path
from typing import Any

STATUSES = ("FINAL", "PENDING_RESEARCHER_TEXT")


def load_release_scope(path: Path) -> dict[str, Any]:
    from omegaconf import OmegaConf

    raw = OmegaConf.to_container(OmegaConf.load(path), resolve=True)
    if not isinstance(raw, dict) or raw.get("schema_version") != 1:
        raise ValueError("release scope must have schema_version 1")
    statements = raw["statements"]
    status = raw.get("statement_status", {name: "FINAL" for name in statements})
    if set(status) != set(statements):
        raise ValueError("statement_status must list exactly the statements")
    for name, state in status.items():
        if state not in STATUSES:
            raise ValueError(f"{name}: unknown status {state!r}")
        text = statements[name]
        if state == "FINAL" and not (isinstance(text, str) and text.strip()):
            raise ValueError(f"{name} is FINAL but has no text")
        if state != "FINAL" and text is not None:
            raise ValueError(f"{name} is {state} but carries text")
    raw["statement_status"] = status
    raw["file_sha256"] = sha256(path.read_bytes()).hexdigest()
    return raw


def require_exportable(scope: dict[str, Any]) -> None:
    """Refuse to export a release while a statement is pending."""
    pending = sorted(name for name, state in scope["statement_status"].items() if state != "FINAL")
    if pending:
        raise ValueError(f"release scope {scope['scope_id']} has pending statements: {pending}")
