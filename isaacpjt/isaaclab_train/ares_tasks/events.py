"""ares_v1 이벤트: 로봇마다 하나의 마찰 (Isaac Lab 기본은 충돌체 (shape) 마다 따로 뽑는다)."""

from __future__ import annotations

import torch
import warp as wp

from isaaclab.envs import mdp
from isaaclab.envs.mdp.events import _RandomizeRigidBodyMaterialPhysx


class randomize_material_per_robot(mdp.randomize_rigid_body_material):
    """randomize_rigid_body_material 과 같은 버킷 (num_buckets 개, startup 에 한 번 뽑음) 을 쓰되
    env 하나의 모든 충돌체에 같은 버킷을 준다 → 로봇 = 하나의 정지 · 운동 마찰.
    make_consistent=True 면 운동 = min(정지, 운동) (부모 클래스가 버킷을 만들 때 처리)."""

    def __call__(self, env, env_ids, static_friction_range, dynamic_friction_range, restitution_range,
                 num_buckets, asset_cfg, make_consistent=False):
        impl = self._impl
        if not isinstance(impl, _RandomizeRigidBodyMaterialPhysx):
            raise RuntimeError(f"PhysX 전용 (지금 {type(impl).__name__}). physics=isaacsim_physx 로 실행하세요.")
        if env_ids is None:
            env_ids = torch.arange(env.scene.num_envs, device="cpu", dtype=torch.int32)
        else:
            env_ids = env_ids.cpu().to(torch.int32)
        n_shapes = impl.asset.root_view.max_shapes
        bucket = torch.randint(0, num_buckets, (len(env_ids), 1), device="cpu").expand(-1, n_shapes)
        materials = wp.to_torch(impl.asset.root_view.get_material_properties())
        materials[env_ids.long()] = impl.material_buckets[bucket]
        impl.asset.root_view.set_material_properties(wp.from_torch(materials, dtype=wp.float32),
                                                     wp.from_torch(env_ids, dtype=wp.int32))
