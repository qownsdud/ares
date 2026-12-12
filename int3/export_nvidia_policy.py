"""NVIDIA 공개 체크포인트 → 브리지용 policy.pt (TorchScript). Isaac Lab 없이 torch 만 있으면 된다.

    ~/isaacsim/python.sh int3/export_nvidia_policy.py <받은 체크포인트.pt> <저장할 policy.pt>
신경망 (관측 235 → 관절 목표 12) 의 행동 부분만 그대로 옮긴다. 값은 바꾸지 않는다.
"""
import sys

import torch


def main(src, dst):
    ck = torch.load(src, map_location="cpu", weights_only=False)
    sd = ck.get("actor_state_dict") or ck.get("model_state_dict") or ck
    keys = [k for k in sd if k.endswith(".weight") and sd[k].ndim == 2 and "critic" not in k]
    layers = []
    for k in keys:
        w, b = sd[k], sd[k[:-6] + "bias"]
        lin = torch.nn.Linear(w.shape[1], w.shape[0])
        lin.weight.data, lin.bias.data = w.clone(), b.clone()
        layers += [lin, torch.nn.ELU()]
    net = torch.nn.Sequential(*layers[:-1]).eval()
    print("층:", [tuple(m.weight.shape) for m in net if isinstance(m, torch.nn.Linear)], "정규화 값:", [k for k in sd if "norm" in k.lower()])
    torch.jit.save(torch.jit.trace(net, torch.zeros(1, net[0].in_features)), dst)
    with torch.no_grad():
        print("확인용 출력 (입력이 모두 0.1):", [round(v, 4) for v in net(torch.full((1, net[0].in_features), 0.1))[0].tolist()])


if __name__ == "__main__":
    main(*sys.argv[1:3])
