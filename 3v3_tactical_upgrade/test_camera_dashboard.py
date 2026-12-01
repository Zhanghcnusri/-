import json
import tempfile
import unittest
from pathlib import Path
from make_camera_dashboard import build, NAMES


class DashboardBuildTests(unittest.TestCase):
    def test_requires_completed_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp);(out/'rgb_cameras').mkdir()
            (out/'match.json').write_text(json.dumps({'completed':False,'states':[],'events':[]}))
            (out/'rgb_cameras/camera_manifest.json').write_text(json.dumps({'frame_count':5}))
            (out/'rgb_cameras/timestamps.json').write_text('[]')
            with self.assertRaises(ValueError):build(out)

    def test_generates_seven_view_page_from_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp);rgb=out/'rgb_cameras';rgb.mkdir()
            (out/'match.json').write_text(json.dumps({'completed':True,'states':[{'t':0,'pose':{},'hp':{},'tactics':{}}],'events':[]}))
            (rgb/'camera_manifest.json').write_text(json.dumps({'frame_count':2,'output_fps':10,'video_start_simulation_time_s':0}))
            (rgb/'timestamps.json').write_text(json.dumps([
                {'simulation_time_s': 0.0, 'frame_age_s': {}},
                {'simulation_time_s': 2.4, 'frame_age_s': {}},
            ]))
            for n in ['overview',*NAMES]:(rgb/f'{n}_rgb.mp4').write_bytes(b'placeholder')
            page=build(out)
            text=page.read_text()
            self.assertIn('red1_rgb.mp4',text)
            self.assertIn('blue3_rgb.mp4',text)
            self.assertNotIn('/*DATA*/',text)
            self.assertIn('const videoTimeAtSim=',text)
            self.assertIn('sim=row.simulation_time_s',text)
            self.assertIn('id="cameraStrip"',text)
            self.assertIn('id="eventFilter"',text)
            self.assertIn('id="redScore"',text)

    def test_chinese_single_file_embeds_all_videos(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp);rgb=out/'rgb_cameras';rgb.mkdir()
            (out/'match.json').write_text(json.dumps({'completed':True,'states':[],'events':[]}))
            (rgb/'camera_manifest.json').write_text(json.dumps({
                'frame_count':2,'output_fps':10,'mosaic_video':'seven_view_mosaic.mp4'}))
            (rgb/'timestamps.json').write_text(json.dumps([
                {'simulation_time_s':0,'frame_age_s':{}},
                {'simulation_time_s':.1,'frame_age_s':{}},
            ]))
            for name in ['overview',*NAMES]:
                (rgb/f'{name}_rgb.mp4').write_bytes(b'video')
            (rgb/'seven_view_mosaic.mp4').write_bytes(b'mosaic')
            page=build(out,language='zh',embed_videos=True,output=out/'share.html',
                       include_comparison=True)
            html=page.read_text(encoding='utf-8')
            self.assertIn('<html lang="zh-CN">',html)
            self.assertIn('3V3 对抗回放',html)
            self.assertEqual(html.count('data:video/mp4;base64,'),8)
            self.assertNotIn('rgb_cameras/red1_rgb.mp4',html)
            self.assertNotIn('href="rgb_cameras/',html)
            self.assertIn('id="realMap"',html)
            self.assertIn('id="compareMap"',html)
            self.assertIn('"jes_vs_marl"',html)
            self.assertIn('"marl_vs_jes"',html)
            self.assertNotIn('/*TACTICS_SCRIPT*/',html)


if __name__=='__main__':unittest.main()
