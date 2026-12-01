"""Bounded, timestamped MP4 encoding for Gazebo RGB sensors."""
import json
import math
import queue
import subprocess
import threading
from collections import deque
from pathlib import Path
from PIL import Image as PILImage, ImageDraw, ImageFont

from r550_rgb_config import RGB


def message_to_rgb(msg):
    """Decode a Gazebo Image message, respecting row stride and pixel format."""
    modes = {3: 'RGB', 4: 'RGBA', 5: 'BGRA', 8: 'BGR'}
    mode = modes.get(int(msg.pixel_format_type))
    if mode is None:
        raise ValueError(f'Unsupported Gazebo image format {msg.pixel_format_type}')
    return PILImage.frombytes('RGB', (msg.width, msg.height), bytes(msg.data), 'raw', mode, msg.step)


def stamp_seconds(msg):
    stamp = msg.header.stamp
    return stamp.sec + stamp.nsec * 1e-9


class VideoPipe:
    def __init__(self, path, size, fps=10):
        self.path = Path(path)
        self.size = size
        self.fps = fps
        self.frames = 0
        self.proc = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo',
             '-pix_fmt', 'rgb24', '-s', f'{size[0]}x{size[1]}',
             '-r', str(fps), '-i', '-', '-an', '-c:v', 'libx264',
             '-preset', 'veryfast', '-crf', '22', '-pix_fmt', 'yuv420p',
             '-movflags', '+faststart', str(self.path)], stdin=subprocess.PIPE)

    def write(self, frame):
        if frame.size != self.size:
            raise ValueError(f'Wrong frame size {frame.size}, expected {self.size}')
        self.proc.stdin.write(frame.convert('RGB').tobytes())
        self.frames += 1

    def close(self):
        self.proc.stdin.close()
        code = self.proc.wait(timeout=45)
        if code:
            raise RuntimeError(f'ffmpeg exited {code}: {self.path}')


class CameraRecorder:
    """Align seven latest measured frames to a regular 10 Hz sim-time grid.

Repeated source frames are recorded explicitly in timestamps.json. Never
    substitute a projected pose drawing for a missing Gazebo camera frame.
    """
    def __init__(self, out, names, fps=10):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.names = ['overview', *names]
        self.fps = fps
        self.lock = threading.RLock()
        self.latest = {}
        self.history = {n: deque(maxlen=40) for n in self.names}
        self.last_selected = {}
        self.pipes = {}
        self.rows = []
        self.next_index = 0
        self.frame_count = 0
        self.dropped_frames = 0
        self.first = True
        self.first_index = 0
        self.mosaic = None
        self.pending = queue.Queue(maxsize=32)
        self.worker = threading.Thread(target=self._worker_loop, name='gazebo-rgb-encoder', daemon=True)
        self.worker_error = None
        self.closed = False
        self.worker.start()

    def update(self, name, frame, stamp):
        if name not in self.names:
            raise KeyError(name)
        if name != 'overview' and frame.size != (RGB.width, RGB.height):
            raise ValueError(f'{name} camera has {frame.size}, expected {(RGB.width, RGB.height)}')
        item = (frame.copy(), float(stamp))
        with self.lock:
            self.latest[name] = item
            self.history[name].append(item)

    def ready(self, start):
        with self.lock:
            return all(n in self.latest and self.latest[n][1] >= start - .5 for n in self.names)

    def _pipe(self, name):
        if name not in self.pipes:
            size = (960, 960) if name == 'overview' else (RGB.width, RGB.height)
            self.pipes[name] = VideoPipe(self.out / f'{name}_rgb.mp4', size, self.fps)
        return self.pipes[name]

    def _mosaic_frame(self, selected):
        canvas = PILImage.new('RGB', (1600, 970), '#071522')
        draw = ImageDraw.Draw(canvas)
        def paste_frame(name, rect, label):
            x,y,w,h = rect
            im = selected[name][0].copy()
            im.thumbnail((w,h))
            canvas.paste(im, (x+(w-im.width)//2,y+(h-im.height)//2))
            draw.rectangle((x,y,x+w,y+h), outline='#4b7185', width=2)
            draw.text((x+8,y+7), label, fill='#f4f8fc')
        paste_frame('overview',(22,50,768,768),'GAZEBO / OVERVIEW')
        for i,n in enumerate(self.names[1:]):
            x=814+(i%2)*384;y=50+(i//2)*265
            paste_frame(n,(x,y,360,203),n.upper()+' / FRONT RGB')
        draw.text((25,833),'SIX FRONT RGB SENSORS · COMMON SIMULATION TIME',fill='#91decd')
        draw.text((25,865),'R550-CLASS PROVISIONAL CAMERA · 640 × 360 · 10 FPS · 90° HFOV',fill='#b8cada')
        return canvas

    def _worker_loop(self):
        try:
            while True:
                item = self.pending.get()
                try:
                    if item is None:break
                    row, selected = item
                    for name in self.names:
                        self._pipe(name).write(selected[name][0])
                    # The expensive seven-view composite is made after the
                    # match, so encoding cannot hold up robot control.
                    self.rows.append(row)
                    self.frame_count += 1
                finally:
                    self.pending.task_done()
        except Exception as exc:
            self.worker_error = exc
            while True:
                try:self.pending.get_nowait();self.pending.task_done()
                except queue.Empty:break

    def record_until(self, sim_elapsed, start):
        if self.worker_error:
            raise RuntimeError('RGB encoder failed') from self.worker_error
        with self.lock:
            available = {n: tuple(self.history[n]) for n in self.names}
            latest = dict(self.latest)
        if self.first and all(n in latest and latest[n][1] >= start-.5 for n in self.names):
            # Seven sensors can publish their first images at different times.
            # Start at the first common time; do not label later images as t=0.
            first_common = max(available[n][0][1] for n in self.names)
            self.next_index = max(0, math.ceil((first_common - start) * self.fps))
            self.first_index = self.next_index
            self.first = False
        while self.next_index / self.fps <= sim_elapsed + 1e-8:
            target_stamp = start + self.next_index / self.fps
            if not all(n in latest and latest[n][1] >= start-.5 for n in self.names):
                break
            selected = {}
            for name in self.names:
                eligible = [item for item in available[name] if item[1] <= target_stamp + 1e-8]
                if eligible:
                    selected[name] = eligible[-1]
                elif name in self.last_selected:
                    # Rendering may advance slowly while the clock moves on.
                    # Repeat the last actual sensor frame; its increasing age
                    # remains visible in timestamps.json.
                    selected[name] = self.last_selected[name]
                else:
                    return
            row = {'frame': self.next_index, 'simulation_time_s': round(self.next_index / self.fps, 3), 'source_stamp_s': {}, 'frame_age_s': {}}
            for name in self.names:
                frame, stamp = selected[name]
                row['source_stamp_s'][name] = round(stamp, 6)
                row['frame_age_s'][name] = round(target_stamp - stamp, 3)
            try:self.pending.put_nowait((row, selected))
            except queue.Full:
                # Keep recent measured views instead of filling the video
                # with the beginning of the match. Remove one whole
                # seven-camera bundle so all streams stay frame aligned.
                try:
                    self.pending.get_nowait()
                    self.pending.task_done()
                    self.dropped_frames += 1
                except queue.Empty:
                    # The worker freed a slot between full and get.
                    pass
                self.pending.put_nowait((row, selected))
            self.last_selected = selected
            self.next_index += 1

    def close(self):
        if self.closed:return
        self.closed = True
        if self.worker.is_alive():
            try:self.pending.put(None, timeout=60)
            except queue.Full:pass
        self.worker.join(timeout=300)
        if self.worker.is_alive():
            raise RuntimeError('RGB encoder thread did not finish')
        pipe_error = None
        for pipe in self.pipes.values():
            try:pipe.close()
            except Exception as exc:
                if pipe_error is None:pipe_error=exc
        if self.worker_error:
            raise RuntimeError('RGB encoder failed') from self.worker_error
        if pipe_error:raise RuntimeError('RGB encoder finalization failed') from pipe_error
        if self.frame_count:
            self._build_mosaic()
        (self.out / 'timestamps.json').write_text(json.dumps(self.rows, indent=2), encoding='utf-8')
        (self.out / 'camera_manifest.json').write_text(json.dumps({
            'source': 'Gazebo Sim RGB camera sensors', 'camera_settings': RGB.to_dict(),
            'output_fps': self.fps, 'frame_count': self.frame_count,
            'grid_frames_skipped': self.dropped_frames,
            'video_start_simulation_time_s': self.rows[0]['simulation_time_s'] if self.rows else None,
            'video_end_simulation_time_s': self.rows[-1]['simulation_time_s'] if self.rows else None,
            'videos': {n: f'{n}_rgb.mp4' for n in self.names},
            'mosaic_video': 'seven_view_mosaic.mp4' if self.mosaic else None,
            'alignment': 'all streams share retained frames; video time is compressed across skipped grid instants; timestamps.json maps each encoded frame to simulation time and source age',
        }, indent=2), encoding='utf-8')

    def _build_mosaic(self):
        """Compose synchronized streams only after the control loop ends."""
        command = mosaic_command(self.out, self.names, self.fps)
        try:
            subprocess.run(command, check=True, timeout=600)
            self.mosaic = True
        except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            # Individual measured-camera videos and the dashboard remain usable.
            self.mosaic = None
            (self.out/'mosaic_error.txt').write_text(str(exc), encoding='utf-8')


def mosaic_command(out, names, fps):
    """Build a seven-view filter with explicit even dimensions."""
    out = Path(out)
    if len(names) != 7:
        raise ValueError('Seven Gazebo RGB streams are required')
    filters = ['[0:v]scale=768:768,setsar=1[v0]']
    for i in range(1, 7):
        filters.append(f'[{i}:v]scale=360:202,setsar=1[v{i}]')
    layout = '0_0|768_0|1128_0|768_202|1128_202|768_404|1128_404'
    filters.append(''.join(f'[v{i}]' for i in range(7)) +
                   f'xstack=inputs=7:layout={layout}:fill=0x071522,format=yuv420p[out]')
    command = ['ffmpeg', '-y', '-loglevel', 'error']
    for name in names:
        command.extend(['-i', str(out / f'{name}_rgb.mp4')])
    command.extend(['-filter_complex', ';'.join(filters), '-map', '[out]',
                    '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23',
                    '-r', str(fps), '-movflags', '+faststart',
                    str(out / 'seven_view_mosaic.mp4')])
    return command


def rebuild_mosaic(run_dir):
    """Recover a finished run's composite without rerunning Gazebo."""
    out = Path(run_dir) / 'rgb_cameras'
    manifest_path = out / 'camera_manifest.json'
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    names = list(manifest['videos'])
    command = mosaic_command(out, names, manifest['output_fps'])
    subprocess.run(command, check=True, timeout=600)
    manifest['mosaic_video'] = 'seven_view_mosaic.mp4'
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    (out / 'mosaic_error.txt').unlink(missing_ok=True)
    return out / 'seven_view_mosaic.mp4'


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--rebuild-mosaic', metavar='RUN_DIRECTORY', required=True)
    args = parser.parse_args()
    print(rebuild_mosaic(args.rebuild_mosaic))
