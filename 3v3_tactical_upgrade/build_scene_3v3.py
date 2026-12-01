"""Generate a six-robot Gazebo 3v3 arena by reusing the verified robot builder."""
import argparse
from pathlib import Path
from math import pi
from build_scene import fixed, box, robot, ROOT

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--size',type=int,choices=[1,3],default=3);args=parser.parse_args()
    s='<?xml version="1.0"?><sdf version="1.9"><world name="arena3v3"><gravity>0 0 -9.81</gravity><physics name="physics" type="ignored"><max_step_size>.002</max_step_size><real_time_factor>1</real_time_factor></physics>'
    for filename,cls in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:s+=f'<plugin filename="gz-sim-{filename}-system" name="gz::sim::systems::{cls}"/>'
    s+='<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin><scene><ambient>.6 .6 .6 1</ambient><background>.025 .045 .075 1</background><shadows>true</shadows></scene>'
    s+='<light name="key" type="directional"><pose>0 0 12 0 0 0</pose><diffuse>.9 .9 .9 1</diffuse><specular>.15 .15 .15 1</specular><direction>-.25 .2 -1</direction><cast_shadows>true</cast_shadows></light>'
    s+=fixed('floor',box('17 17 .1'),'0 0 -.05 0 0 0','.075 .11 .17 1',True)
    for i in range(-8,9):
        s+=fixed(f'grid_x_{i}',box('.015 16 .006'),f'{i} 0 .004 0 0 0','.14 .19 .26 1')
        s+=fixed(f'grid_y_{i}',box('16 .015 .006'),f'0 {i} .004 0 0 0','.14 .19 .26 1')
    for name,size,pose in [('north','16 .2 .5','0 8 .25 0 0 0'),('south','16 .2 .5','0 -8 .25 0 0 0'),('east','.2 16 .5','8 0 .25 0 0 0'),('west','.2 16 .5','-8 0 .25 0 0 0')]:s+=fixed(name,box(size),pose,'.22 .3 .4 1',True)
    starts=[('red1','.86 .12 .19 1',-4,-4,pi/2),('red2','.86 .12 .19 1',0,-5,pi/2),('red3','.86 .12 .19 1',4,-4,pi/2),('blue1','.08 .36 .88 1',-4,4,-pi/2),('blue2','.08 .36 .88 1',0,5,-pi/2),('blue3','.08 .36 .88 1',4,4,-pi/2)]
    for n,c,x,y,yaw in starts:
        if args.size==3 or n in ('red1','blue1'): s+=robot(n,c,x,y,yaw,onboard_camera=True)
    for n,c in [('red','1 .29 .2 1'),('blue','.2 .7 1 1')]:
        for i in range(36):s+=fixed(f'bullet_{n}_{i}','<sphere><radius>.09</radius></sphere>',f'0 0 {-10-i} 0 0 0',c)
        for r in range(1,args.size+1):
            for i in range(2):s+=fixed(f'hp_{n}{r}_{i}',box('.27 .13 .09'),f'0 0 {-60-r*3-i} 0 0 0','.2 1 .6 1')
    s+='<model name="observer"><static>true</static><pose>0 0 17 0 1.57079632679 -1.57079632679</pose><link name="link"><sensor name="overview" type="camera"><always_on>true</always_on><update_rate>20</update_rate><topic>/arena3v3/camera</topic><camera><horizontal_fov>1.03</horizontal_fov><image><width>960</width><height>960</height><format>R8G8B8</format></image><clip><near>.1</near><far>60</far></clip></camera></sensor></link></model>'
    s+='</world></sdf>';p=ROOT/'gazebo/worlds/arena3v3.sdf';p.parent.mkdir(parents=True,exist_ok=True);p.write_text(s,encoding='utf-8');print(p)
if __name__=='__main__':main()
