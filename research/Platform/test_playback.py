"""Portable checks of Gazebo display inputs. No GUI, ROS or PX4 connection."""

import copy
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
import tarfile
from tempfile import TemporaryDirectory
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / 'Replay')]
import guest_display
import play


class Playback(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with TemporaryDirectory() as temp:
            out = Path(temp) / 'display.tar.gz'
            guest_display.create(HERE / 'Fixtures/Review.html', out, HERE / 'Fixtures')
            with tarfile.open(out) as z:
                cls.files = {p.name.removeprefix('Display/'): z.extractfile(p).read()
                             for p in z.getmembers()}
        cls.data = json.loads(cls.files['pairs.json'])
        cls.result = play.prepare(cls.data)

    def test_payload(self):
        checked = {line[66:]:line[:64] for line in self.files['checksums'].decode('ascii').splitlines()}
        self.assertEqual(checked, {p:sha256(v).hexdigest()
                                  for p,v in self.files.items() if p!='checksums'})
        self.assertEqual(set(checked), {'desktop.sh','play.py','run.sh','build.sh',
            'QingyunReplay.cc','FixedView.hh','QingyunReplay.qml','Overlay.qml',
            'pairs.json','arena.py','screen.py'})
        for name in set(checked) - {'desktop.sh','screen.py','pairs.json','arena.py'}:
            self.assertEqual(self.files[name],(HERE / 'Replay' / name).read_bytes())
        self.assertEqual({row['method'] for row in self.data['flights']}, {'APF','PPO'})
        self.assertEqual(len(self.data['flights']),18)
        for p in ('play.py','QingyunReplay.cc','FixedView.hh'):
            for word in (b'"/marker"', b'/fmu/', b'mavlink', b'import rclpy'):
                self.assertNotIn(word, self.files[p])

    def test_every_paired_pose_and_held_endpoint(self):
        rows = self.result['scenes']
        self.assertEqual([r['id'] for r in rows], [r['id'] for r in self.data['layouts']])
        self.assertEqual(len(rows),9)
        self.assertEqual(sum(len(r['frames']) for r in rows),1076)
        for i,row in enumerate(rows):
            layout = self.data['layouts'][i]
            self.assertEqual(row['obstacles'],layout['obstacles'])
            self.assertEqual(row['goal'],layout['goal'])
            for j,name in enumerate(('APF','PPO')):
                flight, = [r for r in self.data['flights'] if r['method']==name and r['layout']==row['id']]
                tr = flight['trace']
                self.assertEqual(row['outcomes'][j],flight['outcome'])
                self.assertEqual(row['frames'][-1][j][:3],tr[-1][1:4])
                self.assertTrue(row['frames'][-1][j][4])
                used = 0
                for index,frame in enumerate(row['frames']):
                    x,y,z,draw,done,t,gap = frame[j]
                    expected = next((p for p in reversed(tr) if p[0] <= index*.16),tr[0])
                    self.assertEqual([t,x,y,z,'nav'],expected)
                    self.assertEqual(done,expected==tr[-1])
                    self.assertAlmostEqual(gap,math.dist((x,y),layout['goal']))
                    if index and row['frames'][index-1][j][4]:
                        self.assertFalse(draw)
                    used += int(draw)
                self.assertLessEqual(used,self.result['trails'])
            self.assertLessEqual(len(layout['obstacles']),self.result['posts'])

    def test_measured_model(self):
        a = self.data['vehicle']['airframe']
        v = self.result['dims']
        self.assertEqual(v['span'],a['wheelbase_m'])
        self.assertEqual([v[k] for k in ('length','width','height')],a['envelope_m'])
        self.assertEqual(v['rotor'],self.data['vehicle']['proxy']['rotor_radius_m'])
        self.assertEqual(v['laserZ'],self.data['vehicle']['lidar']['sim_origin_body_m'][2])

    def test_six_scene_study(self):
        first = copy.deepcopy(self.data)
        first['layouts'] = first['layouts'][:6]
        first['runs'].pop('regression')
        ids = {r['id'] for r in first['layouts']}
        first['flights'] = [r for r in first['flights'] if r['layout'] in ids]
        self.assertEqual(play.prepare(first)['scenes'], self.result['scenes'][:6])

    def test_reject_modified_inputs(self):
        for mutate in (
            lambda d:d.update(verified=False),
            lambda d:d['layouts'].pop(),
            lambda d:d['layouts'][7].update(layout_seed=1),
            lambda d:d['flights'][0].update(method='wrong'),
            lambda d:d['flights'][0].update(integration_pass=False),
            lambda d:d['flights'][0].update(nav_s=0.2),
            lambda d:d['flights'][0].update(outcome='timeout'),
            lambda d:d['flights'][0]['trace'][0].__setitem__(3,math.nan),
            lambda d:d['flights'][0]['trace'][1].__setitem__(0,0.),
            lambda d:d['flights'][0]['trace'][-1].__setitem__(-1,'landing'),
            lambda d:d['flights'][0]['trace'][-1].__setitem__(2,5.8),
        ):
            data = copy.deepcopy(self.data)
            mutate(data)
            with self.assertRaises(ValueError):
                play.prepare(data)


if __name__ == '__main__':
    unittest.main()
