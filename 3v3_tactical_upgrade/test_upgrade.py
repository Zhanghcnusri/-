import math,random,unittest
from combat_rules_3v3 import Combat3v3,Rules3v3
from tactics import TacticalController,intercept,distance
from policy_methods import MethodController,evolve_joint,state_key,ACTIONS,POLICY_PATH
from compare_methods import replay
from safety import MIN_CENTER_DISTANCE, BODY_RADIUS, safe_joint_commands, pair_min_during
from r550_rgb_config import RGB
from build_scene import robot
from camera_recording import CameraRecorder
from PIL import Image as PILImage
import xml.etree.ElementTree as ET
import tempfile

class RefereeTests(unittest.TestCase):
    def setup_game(self):
        g=Combat3v3();p=dict(red1=(-4,0,0),red2=(-6,4,0),red3=(-6,-4,0),blue1=(0,0,0),blue2=(6,4,0),blue3=(6,-4,0))
        return g,p
    def test_rear_damage(self):
        g,p=self.setup_game();g.fire('red1',p['red1'],0,'blue1');g.advance(p,p,.6,.6)
        self.assertEqual(g.hp['blue1'],1)
    def test_front_armor(self):
        g,p=self.setup_game();p['blue1']=(0,0,math.pi);g.fire('red1',p['red1'],0);g.advance(p,p,.6,.6)
        self.assertEqual(g.hp['blue1'],2);self.assertTrue(any(e['event']=='armor_block' for e in g.events))
    def test_side_armor(self):
        g,p=self.setup_game();p['blue1']=(0,0,math.pi/2);g.fire('red1',p['red1'],0);g.advance(p,p,.6,.6)
        self.assertEqual(g.hp['blue1'],2)
    def test_nearest_enemy_intercepts(self):
        g,p=self.setup_game();p['blue2']=(-2,0,0);g.fire('red1',p['red1'],0,'blue1');g.advance(p,p,.6,.6)
        self.assertEqual(g.hp['blue1'],2);self.assertEqual(g.hp['blue2'],1)
    def test_ally_blocks_no_friendly_damage(self):
        g,p=self.setup_game();p['red2']=(-2,0,0);g.fire('red1',p['red1'],0);g.advance(p,p,.6,.6)
        self.assertEqual(g.hp['red2'],2);self.assertEqual(g.hp['blue1'],2)
        self.assertTrue(any(e['event']=='ally_block' for e in g.events))
    def test_wreck_blocks(self):
        g,p=self.setup_game();p['red2']=(-2,0,0);g.hp['red2']=0;g.fire('red1',p['red1'],0);g.advance(p,p,.6,.6)
        self.assertTrue(any(e['event']=='wreck_block' for e in g.events));self.assertEqual(g.hp['blue1'],2)
    def test_moving_body_swept(self):
        g,p=self.setup_game();p['blue1']=(-1,2,0);q=p.copy();q['blue1']=(-1,-2,0)
        g.fire('red1',p['red1'],0);g.advance(p,q,.6,.6)
        self.assertTrue(any(e.get('target')=='blue1' and e['event']!='shot' for e in g.events))
    def test_cooldown_dead_no_fire(self):
        g,p=self.setup_game();self.assertTrue(g.fire('red1',p['red1'],0));self.assertFalse(g.fire('red1',p['red1'],.9))
        self.assertTrue(g.fire('red1',p['red1'],1));g.hp['red1']=0;self.assertFalse(g.fire('red1',p['red1'],2))
    def test_range_expiration(self):
        g,p=self.setup_game();p['blue1']=(6,0,0);g.fire('red1',p['red1'],0);g.advance(p,p,1.,1.)
        self.assertFalse(g.bullets);self.assertEqual(g.hp['blue1'],2)
    def test_wall_blocks(self):
        g,p=self.setup_game();p['red1']=(7.1,0,0);g.fire('red1',p['red1'],0);g.advance(p,p,.2,.2)
        self.assertTrue(any(e['event']=='wall_block' for e in g.events))
    def test_timeout_draw(self):
        g,p=self.setup_game();g.advance(p,p,.1,90);self.assertTrue(g.done);self.assertEqual(g.winner,'draw')
    def test_simultaneous_mutual_knockout(self):
        g=Combat3v3(size=1);g.hp={'red1':1,'blue1':1};p={'red1':(-2,0,math.pi),'blue1':(2,0,0)}
        # In-flight bullets survive their owner's same-step destruction.
        g.bullets=[dict(owner='red1',id=1,x=0,y=0,yaw=0,travel=0),dict(owner='blue1',id=2,x=0,y=0,yaw=math.pi,travel=0)]
        g.advance(p,p,.4,.4);self.assertEqual(g.winner,'draw');self.assertEqual(sum(g.hp.values()),0)
    def test_partial_range_uses_matching_pose_interval(self):
        g,p=self.setup_game();p['blue1']=(6,0,0);q=p.copy();q['blue1']=(0,0,0)
        g.bullets=[dict(owner='red1',id=1,x=0,y=0,yaw=0,travel=5.8)]
        g.advance(p,q,1,1);self.assertEqual(g.hp['blue1'],2)

class TacticsTests(unittest.TestCase):
    def setup_controller(self):
        g=Combat3v3();c=TacticalController(g.cfg);p={n:((i%3-1)*4,-4 if i<3 else 4,math.pi/2 if i<3 else -math.pi/2) for i,n in enumerate(g.names)}
        return g,c,p
    def test_assignment_and_reallocation(self):
        g,c,p=self.setup_controller();u,f,m=c.step(p,g.hp,0)
        self.assertEqual(len(set(m['targets'][n] for n in g.red)),3)
        g.hp['blue1']=0;c.step(p,g.hp,.1);self.assertNotIn('blue1',c.targets.values())
    def test_intercept_leads_laterally(self):
        x,y=intercept((0,0,0),(4,0,0),(0,1));self.assertGreater(y,0);self.assertAlmostEqual(math.hypot(x,y),.72+8*y,places=5)
    def test_ally_suppresses_trigger(self):
        g,c,p=self.setup_controller();p['red1']=(-4,0,0);p['blue1']=(0,0,0);p['red2']=(-2,0,0)
        self.assertFalse(c.clear_shot('red1','blue1',p,(0,0)))
    def test_disabled_stops(self):
        g,c,p=self.setup_controller();g.hp['red1']=0;u,f,m=c.step(p,g.hp,0)
        self.assertEqual(u['red1'],(0,0));self.assertNotIn('red1',f)
    def test_rear_threat_switches_defend(self):
        g,c,p=self.setup_controller();p['red1']=(0,0,0);p['blue1']=(-2,0,0)
        _,_,m=c.step(p,g.hp,0);self.assertEqual(m['modes']['red1'],'DEFEND')
    def test_1v1_supported(self):
        g=Combat3v3(size=1);c=TacticalController(g.cfg,1);p={'red1':(-3,0,0),'blue1':(3,0,math.pi)}
        u,_,_=c.step(p,g.hp,0);self.assertEqual(len(u),2)
    def test_randomized_finite_bounded_commands(self):
        g,c,p=self.setup_controller();rng=random.Random(42)
        for k in range(30):
            p={n:(rng.uniform(-7,7),rng.uniform(-7,7),rng.uniform(-math.pi,math.pi)) for n in g.names}
            u,f,_=c.step(p,g.hp,k*.1)
            for n,(v,w) in u.items():self.assertTrue(math.isfinite(v+w));self.assertLessEqual(abs(v),.9);self.assertLessEqual(abs(w),2.4)
            for n,target in f.items():self.assertNotEqual(n[:3],target[:3])

class MethodTests(unittest.TestCase):
    def test_trained_policy_metadata(self):
        import json
        data=json.loads(POLICY_PATH.read_text())
        self.assertEqual(data['episodes'],350)
        self.assertEqual(data['version'],2)
        self.assertEqual(data['actions'],list(ACTIONS))
        self.assertGreater(data['nonempty_states'],0)
        self.assertTrue(all(len(v)==len(ACTIONS) for v in data['q'].values()))
    def test_joint_search_returns_live_team_actions(self):
        g=Combat3v3();c=MethodController(g.cfg)
        p={n:((i%3-1)*4,-4 if i<3 else 4,math.pi/2 if i<3 else -math.pi/2) for i,n in enumerate(g.names)}
        u,f,info=c.step(p,g.hp,0)
        self.assertEqual(set(info['macro_actions']),set(g.names))
        self.assertEqual(info['methods'],{'red':'JES','blue':'MARL'})
        self.assertTrue(all(math.isfinite(v+w) for v,w in u.values()))
    def test_swap_assigns_methods_to_new_colors(self):
        g=Combat3v3();c=MethodController(g.cfg,red_method='MARL',blue_method='JES')
        p={n:((i%3-1)*4,-4 if i<3 else 4,math.pi/2 if i<3 else -math.pi/2) for i,n in enumerate(g.names)}
        _,_,info=c.step(p,g.hp,0)
        self.assertEqual(info['methods']['blue'],'JES')
        self.assertIn('blue',info['joint_values'])
    def test_episode_replay_completes(self):
        d=replay('JES','MARL',duration=1)
        self.assertTrue(d['completed']);self.assertEqual(d['engine'],'OFFLINE KINEMATIC PREVIEW; NOT GAZEBO')

class SafetyTests(unittest.TestCase):
    def test_one_cell_outer_edge_clearance(self):
        self.assertGreaterEqual(MIN_CENTER_DISTANCE-2*BODY_RADIUS,1.)
    def test_opposing_commands_yield_before_crossing(self):
        poses={'red1':(-1.3,0,0),'blue1':(1.3,0,math.pi)}
        out,info=safe_joint_commands(poses,{'red1':(.9,0),'blue1':(.9,0)},dict.fromkeys(poses,2),0)
        self.assertGreaterEqual(pair_min_during(poses['red1'],poses['blue1'],out['red1'],out['blue1']),MIN_CENTER_DISTANCE-1e-8)
        self.assertTrue(info['yielding'])
    def test_near_pair_cannot_close_further(self):
        poses={'red1':(-1.,0,0),'blue1':(1.,0,math.pi)}
        out,_=safe_joint_commands(poses,{'red1':(.9,0),'blue1':(.9,0)},dict.fromkeys(poses,2),0)
        self.assertGreaterEqual(pair_min_during(poses['red1'],poses['blue1'],out['red1'],out['blue1']),2.-.005-1e-8)
    def test_swap_replays_keep_distance_and_move(self):
        for red,blue in [('JES','MARL'),('MARL','JES')]:
            d=replay(red,blue,duration=5)
            self.assertEqual(d['distance_violations'],0)
            self.assertGreaterEqual(d['min_center_distance'],MIN_CENTER_DISTANCE-1e-3)
            self.assertGreater(d['moving_fraction'],.5)

class CameraTests(unittest.TestCase):
    def test_each_robot_camera_has_unique_topic_and_valid_sdf(self):
        names=['red1','red2','red3','blue1','blue2','blue3']
        roots=[ET.fromstring(f'<sdf>{robot(n,".8 .2 .2 1",0,0,0,onboard_camera=True)}</sdf>') for n in names]
        topics=[]
        for root in roots:
            sensors=root.findall('.//sensor')
            self.assertEqual(len(sensors),1)
            topics.append(sensors[0].findtext('topic'))
            self.assertEqual(int(sensors[0].findtext('./camera/image/width')),RGB.width)
            self.assertEqual(int(sensors[0].findtext('./camera/image/height')),RGB.height)
        self.assertEqual(len(set(topics)),6)
    def test_recorder_requires_every_real_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            r=CameraRecorder(tmp,['red1','blue1'])
            image=PILImage.new('RGB',(RGB.width,RGB.height),'red')
            r.update('red1',image,1.0)
            self.assertFalse(r.ready(1.0))
            r.update('blue1',image,1.0)
            self.assertFalse(r.ready(1.0))

if __name__=='__main__':unittest.main(verbosity=2)
