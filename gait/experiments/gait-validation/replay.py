import argparse
import json

from PIL import Image, ImageDraw
from validate import ROOT, build_model, mujoco, np


def main():
    parser = argparse.ArgumentParser()
    variants = parser.add_mutually_exclusive_group()
    variants.add_argument('--heading', action='store_true')
    variants.add_argument('--startup-case', choices=['baseline', 'shell'])
    parser.add_argument('--output', required=True, help='New output directory for regenerated media')
    args = parser.parse_args()
    output = ROOT / args.output
    output.mkdir(parents=True)
    frames = []
    width, height = 320, 224
    sheet = Image.new('RGB', (width * 3, height * 2))
    labels = ['baseline_heading_20s', 'shell_heading_20s'] if args.heading else ['baseline_20s', 'shell_initial_20s']
    suffix = '_heading' if args.heading else ''
    titles = ['Original', '20 g shell']
    if args.startup_case:
        labels = [f'startup_validation_{profile}_{args.startup_case}' for profile in ['control', 'pulse40']]
        suffix = f'_startup_{args.startup_case}'
        titles = ['Heading control', '0.40 m/s launch']
    for row, (label, title) in enumerate(zip(labels, titles)):
        folder = ROOT / 'results' / label
        trial = json.loads((folder / 'trial_0.json').read_text(encoding='utf8'))
        trace = np.load(folder / 'trial_0.npz')
        model = build_model(ROOT / 'sources' / 'model', trial['shell'])
        data = mujoco.MjData(model)
        camera = mujoco.MjvCamera()
        camera.distance, camera.azimuth, camera.elevation = .51, 135, -10
        times = trace['t']
        with mujoco.Renderer(model, height, width) as renderer:
            def panel(index, subtitle):
                data.qpos[:] = trace['qpos'][index]
                mujoco.mj_forward(model, data)
                camera.lookat[:] = [*data.qpos[:2], .133]
                renderer.update_scene(data, camera=camera)
                image = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(image)
                draw.rectangle((0, 0, width, 21), fill='#151e29')
                draw.text((4, 5), f"{subtitle} | {times[index]:.2f}s | x={data.qpos[0]:.2f} y={data.qpos[1]:.2f} m | yaw={np.degrees(trace['yaw'][index]):.0f}掳", fill='white')
                return image

            indices = [int(np.argmin(abs(times - 1.5)))]
            for leg in (0, 1):
                valid = (trace['command'][:, 0] > 0) & trace['contact'][:, 1-leg] & (trace['clearance'][:, leg] > .003)
                if not valid.any():
                    raise ValueError(f'No confirmed single-support frame for {label}, leg {leg}')
                indices.append(int(np.argmax(np.where(valid, trace['clearance'][:, leg], -1))))
            for column, (name, index) in enumerate(zip(['settled', 'left lifted', 'right lifted'], indices)):
                sheet.paste(panel(index, f'{title}: {name}'), (column * width, row * height))
            for frame_index, index in enumerate(range(0, len(times) - 1, 5)):
                if not row:
                    frames.append(Image.new('RGB', (2 * width, height)))
                frames[frame_index].paste(panel(index, f'{title} (1x)'), (row * width, 0))
    sheet.save(output / f'contact_sheet_seed_0{suffix}.png')
    frames[0].save(output / f'paired_seed_0_1x{suffix}.gif', save_all=True, append_images=frames[1:], duration=100, loop=0)


if __name__ == '__main__':
    main()
