import tempfile
import time
import unittest
from unittest.mock import patch
from pathlib import Path
from PIL import Image

from camera_recording import CameraRecorder, VideoPipe, mosaic_command
from r550_rgb_config import RGB


class FakePipe:
    def __init__(self, path, size, fps):
        self.size=size
        self.frames=[]
    def write(self, frame):
        if frame.size!=self.size:raise ValueError('wrong frame size')
        self.frames.append(frame.copy())
    def close(self):pass


class RecordingTests(unittest.TestCase):
    def test_mosaic_filter_uses_fixed_even_dimensions(self):
        cmd = mosaic_command('rgb_cameras',
                             ['overview','red1','red2','red3','blue1','blue2','blue3'], 10)
        filters = cmd[cmd.index('-filter_complex') + 1]
        self.assertIn('scale=360:202,setsar=1', filters)
        self.assertIn('768_404|1128_404', filters)
        self.assertNotIn('pad=', filters)
        self.assertEqual(cmd.count('-i'), 7)

    def test_repeated_sensor_frame_keeps_original_size(self):
        import camera_recording
        original=camera_recording.VideoPipe
        camera_recording.VideoPipe=FakePipe
        try:
            with tempfile.TemporaryDirectory() as tmp:
                r=CameraRecorder(tmp,['red1','blue1'])
                r.update('overview',Image.new('RGB',(960,960)),1.0)
                for n in ['red1','blue1']:
                    r.update(n,Image.new('RGB',(RGB.width,RGB.height)),1.0)
                r.record_until(.4,1.0)
                with patch.object(r, '_build_mosaic'):
                    r.close()
                self.assertEqual(r.frame_count,5)
                self.assertEqual(len(r.pipes['red1'].frames),5)
                self.assertEqual(r.pipes['red1'].frames[-1].size,(RGB.width,RGB.height))
                self.assertGreater(r.rows[-1]['frame_age_s']['red1'],0)
        finally:
            camera_recording.VideoPipe=original

    def test_slow_encoder_skips_common_frames_with_real_timestamps(self):
        import camera_recording
        class SlowPipe(FakePipe):
            def write(self, frame):
                time.sleep(.003)
                super().write(frame)
        with patch.object(camera_recording, 'VideoPipe', SlowPipe):
            with tempfile.TemporaryDirectory() as tmp:
                r=CameraRecorder(tmp,['red1','blue1'])
                r.update('overview',Image.new('RGB',(960,960)),1.0)
                for n in ['red1','blue1']:
                    r.update(n,Image.new('RGB',(RGB.width,RGB.height)),1.0)
                r.record_until(10,1.0)
                with patch.object(r, '_build_mosaic'):
                    r.close()
                self.assertGreater(r.dropped_frames,0)
                self.assertEqual(len(r.rows),r.frame_count)
                self.assertEqual(len(r.pipes['red1'].frames),r.frame_count)
                self.assertGreaterEqual(r.rows[0]['simulation_time_s'],0)
                self.assertEqual(r.rows[-1]['simulation_time_s'],10)
                self.assertEqual(sorted(x['simulation_time_s'] for x in r.rows),
                                 [x['simulation_time_s'] for x in r.rows])
                self.assertEqual(r.frame_count + r.dropped_frames,101)


if __name__=='__main__':unittest.main()
