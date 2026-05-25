from __future__ import annotations

import os
from pathlib import Path


def _unique_paths(paths: list[str]) -> list[str]:
    out: list[str] = []
    seen: set[str] = set()
    for path in paths:
        if not path:
            continue
        normalized = str(Path(path).expanduser().resolve())
        if normalized in seen:
            continue
        seen.add(normalized)
        out.append(normalized)
    return out


def resolve_sam3_checkpoint_path(
    configured_path: str = "",
    *,
    project_root: str | Path | None = None,
    repo_root: str | Path | None = None,
    cwd: str | Path | None = None,
) -> str:
    search_bases: list[Path] = []
    for raw_path in (project_root, repo_root, cwd, Path.home() / "Document", Path.home() / "Documents"):
        if raw_path is None:
            continue
        search_bases.append(Path(raw_path).expanduser().resolve())

    candidates: list[str] = [
        configured_path,
        os.environ.get("SAM3_CHECKPOINT", ""),
        os.environ.get("SAM3_CKPT", ""),
    ]

    for base in search_bases:
        candidates.extend(
            [
                str(base / "sam3.pt"),
                str(base / "checkpoints" / "sam3.pt"),
                str(base / "models" / "sam3.pt"),
                str(base / "sam3" / "sam3.pt"),
            ]
        )

    for candidate in _unique_paths(candidates):
        if Path(candidate).is_file():
            return candidate
    return configured_path
