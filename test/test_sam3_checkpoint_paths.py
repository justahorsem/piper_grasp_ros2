from pathlib import Path

from src.perception.model_paths import resolve_sam3_checkpoint_path


def test_resolve_sam3_checkpoint_path_prefers_explicit_file(tmp_path):
    explicit = tmp_path / "custom.pt"
    explicit.write_bytes(b"checkpoint")

    resolved = resolve_sam3_checkpoint_path(
        str(explicit),
        project_root=tmp_path / "project",
        repo_root=tmp_path / "repo",
        cwd=tmp_path / "cwd",
    )

    assert resolved == str(explicit.resolve())


def test_resolve_sam3_checkpoint_path_finds_project_local_default(tmp_path, monkeypatch):
    project_root = tmp_path / "project"
    project_root.mkdir()
    default_ckpt = project_root / "sam3.pt"
    default_ckpt.write_bytes(b"checkpoint")

    monkeypatch.delenv("SAM3_CHECKPOINT", raising=False)
    monkeypatch.delenv("SAM3_CKPT", raising=False)

    resolved = resolve_sam3_checkpoint_path(
        "",
        project_root=project_root,
        repo_root=tmp_path / "repo",
        cwd=tmp_path / "cwd",
    )

    assert resolved == str(default_ckpt.resolve())


def test_resolve_sam3_checkpoint_path_uses_environment_override(tmp_path, monkeypatch):
    env_ckpt = tmp_path / "env.pt"
    env_ckpt.write_bytes(b"checkpoint")
    monkeypatch.setenv("SAM3_CHECKPOINT", str(env_ckpt))

    resolved = resolve_sam3_checkpoint_path(
        "",
        project_root=tmp_path / "project",
        repo_root=tmp_path / "repo",
        cwd=tmp_path / "cwd",
    )

    assert resolved == str(env_ckpt.resolve())
