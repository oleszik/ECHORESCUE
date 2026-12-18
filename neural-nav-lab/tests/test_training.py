import json
import pytest
from echorescue_nav.training import train, recover


def test_resume_config_and_corruption(tmp_path):
    run = tmp_path / "train"
    first = train(run, steps=1024)
    assert first["steps"] == 1024 and not first["resumed"]
    second = train(run, steps=2048)
    assert second["previous_steps"] == 1024 and second["steps"] == 2048 and second["resumed"]
    model, _ = recover(run)
    assert model.num_timesteps == 2048
    (run / "checkpoint_000000003000.zip").write_bytes(b"broken")
    (run / "checkpoint_000000003000.json").write_text(json.dumps({"steps":3000}))
    model, _ = recover(run)
    assert model.num_timesteps == 2048
    with pytest.raises(ValueError, match="configuration"):
        train(run, sensors="acoustic", steps=2048)
