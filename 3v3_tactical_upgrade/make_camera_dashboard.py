"""Create an offline, synchronized dashboard from a completed Gazebo run."""
import argparse
import base64
import json
from pathlib import Path

NAMES = ['red1', 'red2', 'red3', 'blue1', 'blue2', 'blue3']
TEMPLATE = Path(__file__).with_name('camera_dashboard_template.html')
ZH_TEMPLATE = Path(__file__).with_name('camera_dashboard_zh_template.html')
TACTICS_SCRIPT = Path(__file__).with_name('camera_dashboard_tactics.js')
COMPARISON_DATA = Path(__file__).with_name('comparison_data.js')


def build(run_dir, language='en', embed_videos=False, output=None, include_comparison=False):
    run_dir = Path(run_dir)
    if language not in ('en', 'zh'):
        raise ValueError('Language must be en or zh')
    if include_comparison and language != 'zh':
        raise ValueError('Integrated comparison is available in the Chinese dashboard')
    match = json.loads((run_dir / 'match.json').read_text(encoding='utf-8'))
    manifest = json.loads((run_dir / 'rgb_cameras/camera_manifest.json').read_text(encoding='utf-8'))
    stamps = json.loads((run_dir / 'rgb_cameras/timestamps.json').read_text(encoding='utf-8'))
    if not match.get('completed') or manifest['frame_count'] < 2:
        raise ValueError('A completed Gazebo run with recorded RGB frames is required')
    if len(stamps) != manifest['frame_count']:
        raise ValueError('RGB timestamp count differs from encoded frame count')
    sources = {name: f'rgb_cameras/{name}_rgb.mp4' for name in ['overview', *NAMES]}
    if not all((run_dir / path).is_file() for path in sources.values()):
        raise FileNotFoundError('One or more Gazebo RGB videos are missing')
    mosaic_source = (f"rgb_cameras/{manifest['mosaic_video']}"
                     if manifest.get('mosaic_video') else None)
    if embed_videos:
        def embed(path):
            return 'data:video/mp4;base64,' + base64.b64encode((run_dir / path).read_bytes()).decode('ascii')
        sources = {name: embed(path) for name, path in sources.items()}
        if mosaic_source:
            if not (run_dir / mosaic_source).is_file():
                raise FileNotFoundError('Mosaic video is missing')
            mosaic_source = embed(mosaic_source)
    comparison = None
    if include_comparison:
        raw = COMPARISON_DATA.read_text(encoding='utf-8').strip()
        prefix = 'window.COMPARISON_DATA='
        if not raw.startswith(prefix) or not raw.endswith(';'):
            raise ValueError('Unexpected comparison data format')
        comparison = json.loads(raw[len(prefix):-1])
        if set(comparison) != {'jes_vs_marl', 'marl_vs_jes'}:
            raise ValueError('Both color-swapped comparison cases are required')
    payload = json.dumps(dict(match=match, manifest=manifest, stamps=stamps,
                              sources=sources, mosaic_source=mosaic_source,
                              comparison=comparison),
                         separators=(',', ':'), ensure_ascii=True)
    if '</script' in payload.lower():
        raise ValueError('Unexpected closing script tag')
    template = (ZH_TEMPLATE if language == 'zh' else TEMPLATE).read_text(encoding='utf-8')
    if template.count('/*DATA*/') != 1:
        raise ValueError('Dashboard template must contain exactly one data placeholder')
    if language == 'zh':
        if template.count('/*TACTICS_SCRIPT*/') != 1:
            raise ValueError('Chinese template must contain the tactics placeholder')
        template = template.replace('/*TACTICS_SCRIPT*/', TACTICS_SCRIPT.read_text(encoding='utf-8'))
    out = Path(output) if output else run_dir / ('camera_dashboard_zh.html' if language == 'zh' else 'camera_dashboard.html')
    out.write_text(template.replace('/*DATA*/', payload), encoding='utf-8')
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run_dir')
    parser.add_argument('--language', choices=['en', 'zh'], default='en')
    parser.add_argument('--embed-videos', action='store_true')
    parser.add_argument('--include-comparison', action='store_true')
    parser.add_argument('--output')
    args = parser.parse_args()
    print(build(args.run_dir, language=args.language,
                embed_videos=args.embed_videos, output=args.output,
                include_comparison=args.include_comparison))
