"""Inference for a deterministic SB3 PPO policy. No layout or teacher inputs."""
import json
from pathlib import Path
import torch


class _ExportedPolicy:
    """The deterministic SB3 actor on CPU. No optimiser, critic or pickle required."""

    def __init__(self, path):
        data = json.loads(path.read_bytes())
        self.layers = []
        self.width = data.get("input_width", 40)
        if self.width not in (40, 76):
            raise ValueError("Unknown navigation interface")
        spec = ((128, self.width, "tanh"), (128, 128, "tanh"), (2, 128, "clip"))
        for layer, (size, inputs, activation) in zip(data["layers"], spec, strict=True):
            w = torch.tensor(layer["weight"], dtype=torch.float32, device="cpu")
            b = torch.tensor(layer["bias"], dtype=torch.float32, device="cpu")
            if (w.shape != (size, inputs) or b.shape != (size,) or layer["activation"] != activation
                    or not torch.isfinite(w).all() or not torch.isfinite(b).all()):
                raise ValueError("Invalid policy layer dimensions, values or activation")
            self.layers.append((w, b, activation))

    def predict(self, data, *, deterministic):
        if not deterministic:
            raise ValueError("Exported actors only support deterministic inference")
        x = torch.as_tensor(data, device="cpu", dtype=torch.float32)
        for weight, bias, activation in self.layers:
            x = torch.nn.functional.linear(x, weight, bias)
            x = x.tanh() if activation == "tanh" else x.clamp(-1.0, 1.0)
        return x.numpy(), None


class EscapePolicy:
    label = "PPO (BC + anchor)"

    def __init__(self, checkpoint: Path, device: str):
        checkpoint = Path(checkpoint)
        if not checkpoint.is_file():
            raise FileNotFoundError(checkpoint)
        self.device = torch.device(device)
        if checkpoint.suffix.lower() == ".json":
            self.model = _ExportedPolicy(checkpoint)
            self.width = self.model.width
        elif checkpoint.suffix.lower() == ".zip":
            from stable_baselines3 import PPO

            self.model = PPO.load(checkpoint, device="cpu")
            if self.model.observation_space.shape not in ((40,), (76,)) or self.model.action_space.shape != (2,):
                raise ValueError("Expected the 40D or 76D navigation interface")
            self.width = self.model.observation_space.shape[0]
            self.model.policy.set_training_mode(False)
        else:
            raise ValueError("Expected an exported actor JSON or a local SB3 ZIP archive")
        self.count = None

    def reset(self, num_envs: int):
        if not isinstance(num_envs, int) or num_envs <= 0:
            raise ValueError("Positive batch size required")
        self.count = num_envs

    @torch.no_grad()
    def act(self, policy_obs: torch.Tensor):
        if policy_obs.shape not in ((self.count, self.width), (self.count, 76)):
            raise ValueError("Call reset with the current batch size before inference")
        data = policy_obs[:, :self.width].detach().cpu().numpy()
        import numpy as np
        if not np.isfinite(data).all():
            raise ValueError("Invalid input")
        action, _ = self.model.predict(data, deterministic=True)
        if action.shape != (self.count, 2) or not np.isfinite(action).all():
            raise ValueError("Invalid prediction")
        return policy_obs.new_tensor(action)
