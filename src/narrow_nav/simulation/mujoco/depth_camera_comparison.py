"""Render a portable RGB and Depth comparison of four Mecanum camera angles."""

from argparse import ArgumentParser
from json import dumps
from math import pi
from pathlib import Path
from webbrowser import open as open_browser

import mujoco
import numpy as np

from narrow_nav.core.seed import derive_seed

from ..configuration import compose_config
from ..d435i_noise import D435iNoiseModel
from ..depth_report import png_data_url
from ..world_builder import build_world
from .depth_camera import DepthCamera
from .human_visuals import HumanVisuals
from .teleop_depth import colorize_depth

ANGLES_DEG = (0, 5, 10, 15)
DISTANCES_M = (3.0, 2.0, 1.0, 0.5)
_OVERRIDES = (
    "robots=mecanum_robot",
    "robots.depth_camera_height_m=0.50",
    "sensors=d435i_vga",
    "worlds=corridor",
    "scenarios=head_on",
    "simulation.human_visuals=quaternius",
    "scenarios.robot.initial_pose=[0,0,0]",
    "scenarios.robot.goal=[4,0]",
    f"scenarios.humans.0.initial_pose=[3,0,{-pi}]",
)


def render_cases(config_dir: Path) -> dict:
    """Keep the robot, actor pose and VGA intrinsics fixed across the comparisons."""
    cases = []
    gl = mujoco.GLContext(640, 480)
    try:
        gl.make_current()
        for angle in ANGLES_DEG:
            config = compose_config(
                config_dir, (*_OVERRIDES, f"sensors.upward_pitch_deg={angle}")
            )
            world = build_world(config)
            profile = world.depth_camera
            model = mujoco.MjSpec.from_string(
                world.mjcf, assets=dict(world.visual_assets)
            ).compile()
            data = mujoco.MjData(model)
            model.vis.map.znear = min(model.vis.map.znear, 0.02 / model.stat.extent)
            model.vis.headlight.active = 1
            model.vis.headlight.ambient[:] = (0.65, 0.65, 0.65)
            model.vis.headlight.diffuse[:] = (0.65, 0.65, 0.65)
            option = mujoco.MjvOption()
            option.geomgroup[3:5] = 0
            option.geomgroup[5] = 1
            visuals = HumanVisuals(model, world.skin_actors)
            actor = model.body(world.scene.humans[0].entity_id)
            mocap_id = actor.mocapid.item()
            camera = DepthCamera(model, f"{world.scene.robot.entity_id}/depth_camera")
            rgb_camera_id = model.camera(f"{world.scene.robot.entity_id}/rgb_camera").id
            noise = D435iNoiseModel(profile.calibration, profile.noise)
            depth_seed = derive_seed(
                world.episode.episode_seed, "sensor", "sensor.depth"
            )
            context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
            try:
                for distance in DISTANCES_M:
                    data.mocap_pos[mocap_id, 0] = distance
                    mujoco.mj_forward(model, data)
                    visuals.update(model, data, 0.0)
                    rgb = camera.capture_rgb(
                        model, data, option, context, rgb_camera_id
                    )
                    _, clean = camera.capture(model, data, option, context, rgb=False)
                    rgb_pixels = np.frombuffer(rgb.pixels, dtype=np.uint8).reshape(
                        rgb.height, rgb.width, 3
                    )
                    noise.reset(depth_seed)
                    measured, _ = noise.apply(clean[::-1])
                    depth = colorize_depth(
                        measured, profile.noise.min_depth_m, profile.noise.max_depth_m
                    )
                    cases.append(
                        {
                            "angle": angle,
                            "distance": distance,
                            "rgb": png_data_url(rgb_pixels),
                            "depth": png_data_url(depth),
                        }
                    )
            finally:
                context.free()
    finally:
        gl.free()
    return {
        "angles": ANGLES_DEG,
        "distances": DISTANCES_M,
        "width": camera.width,
        "height": camera.height,
        "cameraHeight": config.robots.depth_camera_height_m,
        "depthMin": profile.noise.min_depth_m,
        "depthMax": profile.noise.max_depth_m,
        "cases": cases,
    }


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--config-dir", type=Path, default=Path("configs"))
    parser.add_argument(
        "--output", type=Path, default=Path("runs/depth_camera_comparison.html")
    )
    parser.add_argument("--open", action="store_true", help="open the generated HTML")
    args = parser.parse_args()
    payload = render_cases(args.config_dir)
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        _PAGE.replace("/* camera-cases */", dumps(payload)), encoding="utf-8"
    )
    print(output)
    if args.open:
        open_browser(output.as_uri())


_PAGE = """<!doctype html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>So sánh góc camera RGB và Depth</title>
<style>
  :root { color-scheme: dark; font: 16px/1.55 system-ui, sans-serif; color: #e8edf5;
          background: #111620; --muted: #aab8cb; --line: #344155; --surface: #1a2332; }
  * { box-sizing: border-box; }
  body { margin: 0; }
  main { width: min(1440px, calc(100% - 3rem)); margin: 2.6rem auto; }
  h1 { font-size: clamp(1.65rem, 4vw, 2.5rem); letter-spacing: -.035em; line-height: 1.1; margin: 0; }
  p { margin: .65rem 0 0; color: var(--muted); }
  .controls { display: flex; flex-wrap: wrap; align-items: end; gap: 1rem 1.8rem;
              margin: 1.5rem 0; padding: 1rem; border: 1px solid var(--line);
              border-radius: .8rem; background: var(--surface); }
  fieldset { min-width: 0; border: 0; margin: 0; padding: 0; }
  legend { padding: 0; margin-bottom: .35rem; color: var(--muted); font-size: .9rem; }
  .buttons { display: flex; flex-wrap: wrap; gap: .35rem; }
  button { font: inherit; font-weight: 650; color: #edf3ff; background: #253147;
           border: 1px solid #465670; border-radius: .45rem; padding: .35rem .75rem; cursor: pointer; }
  button:hover { background: #33455f; }
  button[aria-pressed="true"] { background: #83dfcf; border-color: #83dfcf; color: #112823; }
  button:focus-visible { outline: 2px solid white; outline-offset: 3px; }
  button:disabled { opacity: .45; cursor: default; }
  .grid { display: grid; grid-template-columns: minmax(0, 1fr); gap: .85rem; }
  .grid.compare { grid-template-columns: repeat(2, minmax(0, 1fr)); }
  article { padding: .8rem; border: 1px solid var(--line); border-radius: .8rem; background: var(--surface); }
  h2 { font-size: 1rem; margin: 0 0 .55rem; }
  .frames { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: .65rem; }
  figure { min-width: 0; margin: 0; }
  figcaption { color: var(--muted); margin-bottom: .25rem; font-size: .85rem; }
  img { display: block; width: 100%; height: auto; border-radius: .35rem; background: #06090e; }
  footer { display: flex; flex-wrap: wrap; align-items: center; gap: .65rem 1.5rem; margin-top: .8rem; }
  .scale { display: flex; align-items: center; gap: .5rem; color: var(--muted); font-size: .85rem; }
  .ramp { width: 8rem; height: .45rem; border-radius: 1rem;
          background: linear-gradient(90deg, #ff281e, #ffc800, #3cdc5a, #0096ff, #281ea0); }
  @media (max-width: 760px) { main { width: calc(100% - 1.4rem); margin: 1.4rem auto; }
    .grid.compare { grid-template-columns: 1fr; } }
  @media (max-width: 415px) { .frames { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<main>
  <header>
    <h1>So sánh góc camera RGB và Depth</h1>
    <p id="setup"></p>
  </header>
  <div class="controls">
    <fieldset><legend>Khoảng cách đến người</legend><div class="buttons" id="distances"></div></fieldset>
    <fieldset><legend>Góc ngẩng</legend><div class="buttons" id="angles"></div></fieldset>
    <div class="buttons">
      <button type="button" id="compare" aria-pressed="false">So sánh 4 góc</button>
      <button type="button" id="play" aria-pressed="false">Phát các mốc</button>
    </div>
  </div>
  <section id="cases" class="grid" aria-label="Ảnh RGB và Depth theo tổ hợp"></section>
  <footer>
    <div class="scale" aria-label="Thang màu Depth"><span id="near"></span><span class="ramp"></span><span id="far"></span></div>
    <span class="scale">Đen · pixel Depth không hợp lệ</span>
  </footer>
  <p>Khoảng cách đo từ tâm robot đến tâm người trên sàn. RGB và Depth dùng hai bộ nội chuẩn và pose quang học theo bản xuất SDK Intel RealSense D435i.</p>
</main>
<script>
const data = /* camera-cases */;
const byId = id => document.getElementById(id);
const meters = value => `${value.toLocaleString('vi-VN')} m`;
let distance = 1, angle = 5, compare = false, timer = null, direction = 1;

function panel(label, source, description) {
  const figure = document.createElement('figure');
  const caption = document.createElement('figcaption');
  caption.textContent = label;
  const image = new Image(data.width, data.height);
  image.src = source;
  image.alt = `${label}, ${description}`;
  figure.append(caption, image);
  return figure;
}

function choices(id, values, label, select) {
  for (const value of values) {
    const button = document.createElement('button');
    button.type = 'button';
    button.textContent = label(value);
    button.dataset.value = value;
    button.onclick = () => { stop(); select(value); render(); };
    byId(id).append(button);
  }
}

function render() {
  for (const button of byId('distances').children) {
    button.setAttribute('aria-pressed', Number(button.dataset.value) === distance);
  }
  for (const button of byId('angles').children) {
    button.disabled = compare;
    button.setAttribute('aria-pressed', !compare && Number(button.dataset.value) === angle);
  }
  byId('compare').setAttribute('aria-pressed', compare);
  const container = byId('cases');
  container.classList.toggle('compare', compare);
  const selected = data.cases.filter(item => item.distance === distance && (compare || item.angle === angle));
  container.replaceChildren(...selected.map(item => {
    const card = document.createElement('article');
    const name = document.createElement('h2');
    const description = `${item.angle}° · ${meters(item.distance)}`;
    name.textContent = description;
    const frames = document.createElement('div');
    frames.className = 'frames';
    frames.append(panel('RGB', item.rgb, description), panel('Depth có mô hình nhiễu', item.depth, description));
    card.append(name, frames);
    return card;
  }));
}

function stop() {
  clearInterval(timer);
  timer = null;
  byId('play').textContent = 'Phát các mốc';
  byId('play').setAttribute('aria-pressed', false);
}

byId('setup').textContent = `MuJoCo · Camera cao ${data.cameraHeight * 100} cm · RGB và Depth ${data.width} × ${data.height}`;
byId('near').textContent = meters(data.depthMin);
byId('far').textContent = meters(data.depthMax);
choices('distances', data.distances, meters, value => distance = value);
choices('angles', data.angles, value => `${value}°`, value => angle = value);
byId('compare').onclick = () => { compare = !compare; render(); };
byId('play').onclick = () => {
  if (timer !== null) { stop(); return; }
  distance = data.distances[0];
  direction = 1;
  byId('play').textContent = 'Dừng';
  byId('play').setAttribute('aria-pressed', true);
  render();
  timer = setInterval(() => {
    const index = data.distances.indexOf(distance);
    if (index + direction < 0 || index + direction === data.distances.length) direction *= -1;
    distance = data.distances[index + direction];
    render();
  }, 1100);
};
render();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
