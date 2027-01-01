from pathlib import Path

import pytest


@pytest.mark.parametrize("parent", ["reports","build","install","log","runtime","ordinary"])
def test_inputs_below_artifact_named_ancestors_are_included(tmp_path, monkeypatch, parent):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/"scripts"))
    import freeze_manifest as m
    root = tmp_path/parent/"replica"
    monkeypatch.setattr(m,"ROOT",root)
    monkeypatch.setattr(m,"FROZEN_DOC",root/"docs/FROZEN.md")
    for f in ["src/package/code.py","docs/FROZEN.md","tests/test_example.py",
              "config/thresholds.yaml","scripts/__pycache__/compiled.pyc",
              "src/package/build/generated.py","README.md"]:
        p=root/f
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("input")
    assert {str(f.relative_to(root)) for f in m.iter_files()} == {
        "src/package/code.py","tests/test_example.py","config/thresholds.yaml","README.md"}
