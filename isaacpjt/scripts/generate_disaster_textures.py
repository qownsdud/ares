"""Generate seamless procedural PBR & stratified smoke textures for the Hospital Fire Disaster scene.

Textures are saved to isaacpjt/scenes/textures/ and referenced via relative USD paths (./textures/*.png).
"""

from pathlib import Path
import numpy as np
from PIL import Image

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
TEX_DIR = ISAACPJT_DIR / "scenes" / "textures"


def tileable_fbm(size: int, octaves: int, seed: int, persistence: float = 0.55) -> np.ndarray:
    """Fast tileable 2D fractional Brownian motion noise in [0, 1] via FFT spectrum shaping."""
    rng = np.random.default_rng(seed)
    acc = np.zeros((size, size), dtype=np.float32)
    amp = 1.0
    amp_sum = 0.0
    freq_grid = np.fft.fftfreq(size) * size
    fx, fy = np.meshgrid(freq_grid, freq_grid)
    r = np.sqrt(fx * fx + fy * fy)

    for oct_i in range(octaves):
        cutoff = 2.5 * (2 ** oct_i)
        phase = rng.uniform(0.0, 2.0 * np.pi, size=(size, size))
        spec = np.exp(1j * phase) * np.exp(-((r / cutoff) ** 2))
        spec[0, 0] = 0.0
        layer = np.fft.ifft2(spec).real.astype(np.float32)
        layer = (layer - layer.min()) / (layer.max() - layer.min() + 1e-6)
        acc += amp * layer
        amp_sum += amp
        amp *= persistence

    acc /= amp_sum
    acc = (acc - acc.min()) / (acc.max() - acc.min() + 1e-6)
    return acc


def generate_all(out_dir: Path = TEX_DIR) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Three seamless turbulent dark smoke canopy RGBA textures (512x512)
    for idx in range(3):
        n1 = tileable_fbm(512, octaves=5, seed=101 + idx * 17, persistence=0.58)
        n2 = tileable_fbm(512, octaves=4, seed=211 + idx * 23, persistence=0.52)
        # Organic billowy clouds with smooth soft edges
        density = np.clip((n1 * 0.68 + n2 * 0.32 - 0.16) / 0.72, 0.0, 1.0)
        density = density * density * (3.0 - 2.0 * density)  # smoothstep

        # Dark charcoal-gray smoke (slightly lighter soot highlights, deep black cores)
        lum = np.clip(0.035 + 0.075 * (1.0 - density) + 0.03 * n2, 0.02, 0.14)
        rgba = np.zeros((512, 512, 4), dtype=np.uint8)
        rgba[..., 0] = np.clip(lum * 255.0 * 1.04, 0, 255).astype(np.uint8)
        rgba[..., 1] = np.clip(lum * 255.0 * 1.00, 0, 255).astype(np.uint8)
        rgba[..., 2] = np.clip(lum * 255.0 * 1.02, 0, 255).astype(np.uint8)
        rgba[..., 3] = np.clip(density * 255.0, 0, 255).astype(np.uint8)
        Image.fromarray(rgba, mode="RGBA").save(out_dir / f"smoke_canopy_{idx}.png")

    # 2. Charred rubble & ash floor albedo (512x512) + subtle smoldering ember emissive
    base = tileable_fbm(512, octaves=6, seed=307, persistence=0.62)
    fine = tileable_fbm(512, octaves=5, seed=409, persistence=0.65)
    ash = np.clip(0.11 + 0.18 * base + 0.10 * fine, 0.08, 0.38)
    # Mix charcoal black, ash gray, and scorched plaster debris flecks so 3D rough terrain relief pops!
    rgb = np.zeros((512, 512, 3), dtype=np.uint8)
    rgb[..., 0] = np.clip((ash * 1.06) * 255.0, 0, 255).astype(np.uint8)
    rgb[..., 1] = np.clip((ash * 1.00) * 255.0, 0, 255).astype(np.uint8)
    rgb[..., 2] = np.clip((ash * 0.96) * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(rgb, mode="RGB").save(out_dir / "charred_rubble_albedo.png")

    # Subtle glowing ember cracks (only very hot rare spots)
    ember_noise = tileable_fbm(512, octaves=5, seed=521, persistence=0.60)
    hot = np.clip((ember_noise - 0.80) / 0.20, 0.0, 1.0) ** 2.2
    em = np.zeros((512, 512, 3), dtype=np.uint8)
    em[..., 0] = np.clip(hot * 255.0, 0, 255).astype(np.uint8)
    em[..., 1] = np.clip((hot ** 1.6) * 115.0, 0, 255).astype(np.uint8)
    em[..., 2] = np.clip((hot ** 2.4) * 18.0, 0, 255).astype(np.uint8)
    Image.fromarray(em, mode="RGB").save(out_dir / "charred_rubble_emissive.png")

    # 3. Burned/scorched gypsum ceiling & plaster debris texture (512x512)
    plaster = tileable_fbm(512, octaves=5, seed=613, persistence=0.58)
    scorch = tileable_fbm(512, octaves=4, seed=701, persistence=0.55)
    p_lum = np.clip(0.10 + 0.30 * plaster * (1.0 - 0.55 * scorch), 0.08, 0.42)
    p_rgb = np.zeros((512, 512, 3), dtype=np.uint8)
    p_rgb[..., 0] = np.clip(p_lum * 255.0 * 1.06, 0, 255).astype(np.uint8)
    p_rgb[..., 1] = np.clip(p_lum * 255.0 * 0.98, 0, 255).astype(np.uint8)
    p_rgb[..., 2] = np.clip(p_lum * 255.0 * 0.92, 0, 255).astype(np.uint8)
    Image.fromarray(p_rgb, mode="RGB").save(out_dir / "burned_plaster_albedo.png")

    # 4. Soft radial soot scorch stain decal (256x256 RGBA)
    yy, xx = np.mgrid[-1:1:256j, -1:1:256j]
    rr = np.sqrt(xx * xx + yy * yy)
    soot_n = tileable_fbm(256, octaves=4, seed=809, persistence=0.55)
    alpha = np.clip((1.0 - rr) * (0.65 + 0.55 * soot_n), 0.0, 1.0) ** 1.4
    s_rgba = np.zeros((256, 256, 4), dtype=np.uint8)
    s_rgba[..., :3] = 10
    s_rgba[..., 3] = np.clip(alpha * 225.0, 0, 255).astype(np.uint8)
    Image.fromarray(s_rgba, mode="RGBA").save(out_dir / "soot_scorch.png")

    print("Generated disaster PBR & smoke textures in:", out_dir)


if __name__ == "__main__":
    generate_all()
