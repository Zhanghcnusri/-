#!/usr/bin/env python3
"""Gazebo 3v3 tactical duel with six physical robot models and a virtual referee."""
import argparse,json,math,subprocess,time,threading
from pathlib import Path
from PIL import Image as PILImage,ImageDraw,ImageFont
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.image_pb2 import Image
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean
from combat_rules_3v3 import Combat3v3,Rules3v3,wrap,clamp,team
from tactics import TacticalController
from policy_methods import MethodController
from safety import MIN_CENTER_DISTANCE,minimum_pair
from camera_recording import CameraRecorder, message_to_rgb, stamp_seconds
from r550_rgb_config import RGB

ROOT=Path(__file__).resolve().parent
NAMES=['red1','red2','red3','blue1','blue2','blue3']; RED=NAMES[:3];BLUE=NAMES[3:]
def font(size,bold=False):return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf',size)
def alive(hp,n):return hp.get(n,0)>0
def distance(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])

class Runner:
    def __init__(self,args):
        self.args=args;self.out=ROOT/'results'/args.name;self.out.mkdir(parents=True,exist_ok=True)
        self.lock=threading.RLock();self.node=Node();self.pose={};self.last_pose={};self.sim=0.;self.frame=None;self.frame_sim=0.;self.start=None
        self.game=Combat3v3(Rules3v3(duration=args.duration),size=args.size);self.names=self.game.names;self.tactics=MethodController(self.game.cfg,size=args.size,red_method=args.red_method,blue_method=args.blue_method,seed=args.seed);self.tactical={};self.events_printed=0;self.log=[];self.last_log=-1;self.last_video=-1;self.video_frames=0;self.encoder=None;self.visual_time=-99;self.phase='WAITING FOR GAZEBO';self.last_progress=-1;self.minimum_measured=float('inf');self.spacing_violations=0;self.moving_ticks=0;self.control_ticks=0
        self.cameras = CameraRecorder(self.out / 'rgb_cameras', self.names, RGB.fps)
        self.camera_errors = []
        self.pose_delay_started=None
        self.pubs={n:self.node.advertise('/'+n+'/cmd_vel',Twist) for n in self.names}
        self.node.subscribe(Pose_V,'/world/arena3v3/pose/info',self.pose_cb);self.node.subscribe(Pose_V,'/world/arena3v3/dynamic_pose/info',self.pose_cb)
        self.node.subscribe(Clock,'/world/arena3v3/clock',self.clock_cb);self.node.subscribe(Image,'/arena3v3/camera',self.image_cb)
        for n in self.names:
            self.node.subscribe(Image, f'/arena3v3/{n}/rgb', self.make_camera_cb(n))
    def pose_cb(self,msg):
        with self.lock:
            for p in msg.pose:
                if p.name in self.names:
                    q=p.orientation;self.pose[p.name]=(p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)));self.last_pose[p.name]=time.monotonic()
    def clock_cb(self,msg):
        with self.lock:self.sim=msg.sim.sec+msg.sim.nsec*1e-9
    def image_cb(self,msg):
        stamp=stamp_seconds(msg)
        with self.lock:
            self.frame=(msg.width,msg.height,bytes(msg.data),msg.pixel_format_type,msg.step)
            self.frame_sim=stamp
        try:self.cameras.update('overview',message_to_rgb(msg),stamp)
        except Exception as exc:self.camera_errors.append(f'overview: {exc}')
    def make_camera_cb(self,name):
        def callback(msg):
            try:self.cameras.update(name,message_to_rgb(msg),stamp_seconds(msg))
            except Exception as exc:self.camera_errors.append(f'{name}: {exc}')
        return callback
    def request(self,req,typ):return self.node.request('/world/arena3v3/set_pose_vector',req,typ,Boolean,500)
    def control(self,pause):
        c=WorldControl();c.pause=pause
        return self.node.request('/world/arena3v3/control',c,WorldControl,Boolean,500)
    def cmd(self,n,u):
        m=Twist();m.linear.x=float(clamp(u[0],-.9,.9));m.angular.z=float(clamp(u[1],-2.4,2.4));self.pubs[n].publish(m)
    def visual(self,poses):
        pv=Pose_V()
        def add(name,x,y,z):
            p=pv.pose.add();p.name=name;p.position.x=x;p.position.y=y;p.position.z=z;p.orientation.w=1.
        active={(team(b['owner']),b['id']%36):b for b in self.game.bullets}
        for n in ['red','blue']:
            for i in range(36):
                b=active.get((n,i));add(f'bullet_{n}_{i}',b['x'] if b else 0.,b['y'] if b else 0.,.45 if b else -10.)
            for r in range(1,self.args.size+1):
                n2=f'{n}{r}';p=poses.get(n2,(0,0,0))
                for i in range(2):add(f'hp_{n}{r}_{i}',p[0]+(i-.5)*.35,p[1],.88 if i<self.game.hp[n2] else -10.)
        try:self.request(pv,Pose_V)
        except Exception:pass
    def render(self,t):
        if self.frame is None:return
        w,h,data,fmt,step=self.frame;mode={3:'RGB',4:'RGBA',5:'BGRA',8:'BGR'}.get(fmt)
        if mode is None:return
        im=PILImage.frombytes('RGB',(w,h),data,'raw',mode,step).resize((900,900));canvas=PILImage.new('RGB',(1440,1000),(8,18,31));canvas.paste(im,(12,54));d=ImageDraw.Draw(canvas)
        d.text((28,12),f'GAZEBO SIM 8.15  /  {self.args.size}V{self.args.size} TACTICAL DUEL',font=font(21,True),fill='#e8f2ff');d.text((1000,58),'MATCH STATUS',font=font(15,True),fill='#7bded3');d.text((1000,88),f'{t:05.1f} / {self.args.duration:.0f} s',font=font(29,True),fill='white');d.text((1000,130),self.phase,font=font(13,True),fill='#ffcf73')
        for j,team in enumerate(['red','blue']):
            yy=176+j*190;col='#f17b88' if team=='red' else '#72b9fb';d.text((1000,yy),team.upper()+' TEAM',font=font(19,True),fill=col);names=[team+str(i+1) for i in range(self.args.size)]
            for k,n in enumerate(names):
                y=yy+39+k*43;d.text((1000,y),n.upper(),font=font(12,True),fill='#c5d6e9')
                for i in range(2):d.rounded_rectangle((1080+i*82,y-1,1153+i*82,y+18),4,fill='#53dda8' if i<self.game.hp[n] else '#24364b')
                d.text((1248,y+1),f'{self.game.hp[n]}/2',font=font(11),fill='#b9c9db')
        d.text((1000,584),'METHODS / RULES',font=font(14,True),fill='#7bded3');lines=[f'RED: {self.args.red_method}  /  BLUE: {self.args.blue_method}','JES: joint evolutionary search','MARL: trained tabular Q policy','Rear weak arc: 90 deg','Cooldown 1.0 s / 2 HP','Range 6 m / speed 8 m/s']
        for i,line in enumerate(lines):d.text((1000,616+i*26),line,font=font(13),fill='#c3d3e4')
        d.text((1000,792),'EVENT FEED',font=font(14,True),fill='#7bded3')
        ev=[e for e in self.game.events if e['event']!='shot'][-5:]
        for i,e in enumerate(ev):
            lab=e['event'].replace('_',' ').upper();who=e.get('target',e.get('robot',e.get('winner','')));d.text((1000,824+i*28),f'{e["time"]:05.1f} {lab}',font=font(11,True),fill='#ffcf73' if 'hit' in e['event'] else '#c5d6e9');
            if who:d.text((1210,824+i*28),str(who).upper(),font=font(11),fill='#8399b3')
        label='RESULT: '+str(self.game.winner).upper() if self.game.done else self.phase;d.text((28,965),label,font=font(16,True),fill='#9be7d5')
        if self.encoder is None:
            self.encoder=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1440x1000','-r','10','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(self.out/'gazebo_3v3_demo.mp4')],stdin=subprocess.PIPE);canvas.save(self.out/'preview.png')
        expected=int(max(0,t)*10)+1
        for _ in range(max(0,expected-self.video_frames)):self.encoder.stdin.write(canvas.tobytes());self.video_frames+=1
        if any(e['event']=='rear_hit' and abs(e['time']-t)<.25 for e in self.game.events):canvas.save(self.out/'rear_hit.png')
        if self.game.done:canvas.save(self.out/'final.png')
    def run(self):
        self.control(False);deadline=time.monotonic()+90
        while time.monotonic()<deadline:
            with self.lock:ready=len(self.pose)==len(self.names) and self.sim>.05 and self.frame is not None and self.cameras.ready(self.sim-.5)
            if ready:break
            time.sleep(.1)
        if not ready:raise RuntimeError(f'Gazebo inputs missing: {len(self.pose)}/{len(self.names)} poses, RGB={list(self.cameras.latest)}, errors={self.camera_errors[-4:]}')
        with self.lock:old=self.pose.copy();last=self.sim;self.start=self.sim
        print('MEASURED_GAZEBO_TACTICAL_READY',self.pose,flush=True);wall=time.monotonic();finished=None
        try:
            while time.monotonic()-wall<self.args.duration*12+120:
                time.sleep(.005)
                with self.lock:sim=self.sim;poses=self.pose.copy();frame_t=self.frame_sim
                if sim-last<.025:continue
                if any(time.monotonic()-self.last_pose.get(n,0)>15 for n in self.names):
                    if self.pose_delay_started is None:
                        self.pose_delay_started=time.monotonic()
                        print('POSE_STREAM_DELAY',round(sim-self.start,2),{n:round(time.monotonic()-self.last_pose.get(n,0),1) for n in self.names},flush=True)
                    if time.monotonic()-self.pose_delay_started>60:
                        raise RuntimeError('Gazebo pose stream did not recover within 60 wall seconds')
                    continue
                self.pose_delay_started=None
                dt=sim-last;t=sim-self.start
                measured=minimum_pair(poses)[0];self.minimum_measured=min(self.minimum_measured,measured);self.spacing_violations+=int(measured<MIN_CENTER_DISTANCE-1e-8)
                if not self.game.done:
                    self.game.advance(old,poses,dt,t)
                    if not self.game.done:
                        commands,fire,self.tactical=self.tactics.step(poses,self.game.hp,t)
                        self.phase=f'{self.args.red_method} vs {self.args.blue_method}'
                        for n,u in commands.items(): self.cmd(n,u)
                        self.control_ticks+=1;self.moving_ticks+=int(any(abs(v)>.05 for v,w in commands.values()))
                        for n,target in fire.items(): self.game.fire(n,poses[n],t,target)
                else:
                    for n in self.names:self.cmd(n,(0,0))
                    if finished is None:finished=t
                for e in self.game.events[self.events_printed:]:print(json.dumps(e),flush=True)
                self.events_printed=len(self.game.events)
                if t-self.visual_time>.08:self.visual(poses);self.visual_time=t
                if t-self.last_log>.09:self.log.append({'t':round(t,3),'pose':poses,'hp':self.game.hp.copy(),'bullets':[b.copy() for b in self.game.bullets],'tactics':self.tactical});self.last_log=t
                if self.args.legacy_video and frame_t-self.start>=self.last_video+.1:self.render(t);self.last_video=frame_t-self.start
                self.cameras.record_until(t,self.start)
                if int(t)//10>self.last_progress:print('SIM_PROGRESS',round(t,1),self.game.hp,flush=True);self.last_progress=int(t)//10
                old=poses;last=sim
                if finished is not None and t-finished>2.5:break
            else:raise RuntimeError('wall-clock timeout')
        finally:
            for n in self.names:self.cmd(n,(0,0))
            if self.encoder:self.encoder.stdin.close();self.encoder.wait(timeout=30)
            self.cameras.close()
            (self.out/'match.json').write_text(json.dumps({'engine':'Gazebo Sim 8.15 physics + camera','mode':f'{self.args.size}v{self.args.size} combat','size':self.args.size,'completed':self.game.done,'red_method':self.args.red_method,'blue_method':self.args.blue_method,'seed':self.args.seed,'algorithm':'JES joint evolutionary macro search versus shared-parameter independent Q learning; common local controller','rules':vars(self.game.cfg),'roles':self.tactics.roles,'winner':self.game.winner,'health':self.game.hp,'events':self.game.events,'states':self.log,'video_frames':self.video_frames,'rgb_camera_config':RGB.to_dict(),'rgb_camera_frames':self.cameras.frame_count,'rgb_camera_errors':self.camera_errors[-20:],'required_center_distance_m':MIN_CENTER_DISTANCE,'minimum_measured_center_distance_m':self.minimum_measured,'measured_spacing_violations':self.spacing_violations,'moving_control_fraction':self.moving_ticks/max(1,self.control_ticks)},indent=2))
        print('MATCH_COMPLETE_3V3',self.game.winner,self.game.hp,
              'rgb_frames',self.cameras.frame_count,
              'legacy_hud_frames',self.video_frames,flush=True)
        if self.game.done and self.cameras.frame_count>1:
            from make_camera_dashboard import build
            print('CAMERA_DASHBOARD',build(self.out),flush=True)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--name',default='upgrade');ap.add_argument('--duration',type=float,default=90);ap.add_argument('--size',type=int,choices=[1,3],default=3);ap.add_argument('--red-method',choices=['JES','MARL','BASELINE'],default='JES');ap.add_argument('--blue-method',choices=['JES','MARL','BASELINE'],default='MARL');ap.add_argument('--seed',type=int,default=17);ap.add_argument('--legacy-video',action='store_true');ap.add_argument('--existing',action='store_true');a=ap.parse_args();server=None;stream=None
    try:
        if not a.existing:
            stream=open(ROOT/'server_3v3.log','w');server=subprocess.Popen(['gz','sim','-s','--headless-rendering',str(ROOT/'gazebo/worlds/arena3v3.sdf')],stdout=stream,stderr=stream);time.sleep(4)
        Runner(a).run()
    finally:
        if server:
            server.terminate()
            try: server.wait(timeout=8)
            except subprocess.TimeoutExpired: server.kill();server.wait()
if __name__=='__main__':main()
