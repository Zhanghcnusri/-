"""Generate a self-contained Gazebo Harmonic world with real differential drives."""
from pathlib import Path
from math import pi
from r550_rgb_config import RGB

ROOT=Path(__file__).resolve().parent
def mat(c):return f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>'
def visual(name,geom,pose='0 0 0 0 0 0',color='.3 .4 .5 1'):
    return f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry>{mat(color)}</visual>'
def box(size):return f'<box><size>{size}</size></box>'
def cyl(r,l):return f'<cylinder><radius>{r}</radius><length>{l}</length></cylinder>'
def fixed(name,geom,pose,color,collision=False):
    col=f'<collision name="c"><geometry>{geom}</geometry></collision>' if collision else ''
    return f'<model name="{name}"><static>true</static><pose>{pose}</pose><link name="link">{col}{visual("v",geom,color=color)}</link></model>'
def robot(name,color,x,y,yaw,onboard_camera=False):
    pre=name+'_'
    s=f'<model name="{name}"><pose>{x} {y} .02 0 0 {yaw}</pose><self_collide>false</self_collide>'
    s+=f'<link name="{pre}base"><pose>0 0 .27 0 0 0</pose><inertial><mass>8</mass><inertia><ixx>.22</ixx><iyy>.3</iyy><izz>.32</izz></inertia></inertial>'
    s+=f'<collision name="body_collision"><geometry>{box(".82 .62 .26")}</geometry></collision>'
    s+=visual('body',box('.82 .62 .26'),color=color)
    s+=visual('nose',box('.13 .4 .10'),'.38 0 .12 0 0 0','.9 .94 1 1')
    s+=visual('barrel',cyl(.055,.35),'.52 0 .10 0 1.570796 0','.8 .85 .9 1')
    s+=visual('rear_weakpoint',box('.035 .54 .2'),'-.422 0 0 0 0 0','1 .63 .05 1')
    if onboard_camera:
        # Sensor pose is relative to the base link, which starts 0.27 m up.
        # Gazebo's camera frame looks along +X; the optical image is published
        # on a unique topic for each vehicle.
        c=RGB
        s+=visual('rgb_camera_housing',box('.09 .12 .08'),
                  f'{c.mount_x_m-.035} {c.mount_y_m} {c.mount_z_above_base_m} 0 0 0',
                  '.12 .17 .22 1')
        s+=f'<sensor name="front_rgb" type="camera"><pose>{c.mount_x_m} {c.mount_y_m} {c.mount_z_above_base_m} 0 {c.pitch_rad} 0</pose><always_on>true</always_on><update_rate>{c.fps}</update_rate><topic>/arena3v3/{name}/rgb</topic><camera><horizontal_fov>{c.horizontal_fov_rad}</horizontal_fov><image><width>{c.width}</width><height>{c.height}</height><format>R8G8B8</format></image><clip><near>{c.near_m}</near><far>{c.far_m}</far></clip></camera></sensor>'
    s+='</link>'
    for side,yy in [('left',.37),('right',-.37)]:
        s+=f'<link name="{pre}{side}_wheel"><pose>0 {yy} .17 1.570796 0 0</pose><inertial><mass>.5</mass><inertia><ixx>.005</ixx><iyy>.005</iyy><izz>.005</izz></inertia></inertial>'
        s+=f'<collision name="c"><geometry>{cyl(.17,.09)}</geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>'
        s+=visual('tire',cyl(.17,.09),color='.045 .055 .075 1')+'</link>'
        s+=f'<joint name="{pre}{side}_joint" type="revolute"><parent>{pre}base</parent><child>{pre}{side}_wheel</child><axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'
    for k,xx in enumerate([-.3,.3]):
        s+=f'<link name="{pre}caster{k}"><pose>{xx} 0 .075 0 0 0</pose><inertial><mass>.1</mass><inertia><ixx>.0001</ixx><iyy>.0001</iyy><izz>.0001</izz></inertia></inertial><collision name="c"><geometry><sphere><radius>.075</radius></sphere></geometry><surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision></link><joint name="{pre}caster{k}_fixed" type="fixed"><parent>{pre}base</parent><child>{pre}caster{k}</child></joint>'
    s+=f'<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive"><left_joint>{pre}left_joint</left_joint><right_joint>{pre}right_joint</right_joint><wheel_separation>.74</wheel_separation><wheel_radius>.17</wheel_radius><topic>/{name}/cmd_vel</topic><odom_topic>/{name}/odom</odom_topic><odom_publish_frequency>40</odom_publish_frequency><min_linear_velocity>-1.2</min_linear_velocity><max_linear_velocity>1.2</max_linear_velocity><min_angular_velocity>-2.5</min_angular_velocity><max_angular_velocity>2.5</max_angular_velocity></plugin>'
    return s+'</model>'

def main():
    s='<?xml version="1.0"?><sdf version="1.9"><world name="duel"><gravity>0 0 -9.81</gravity><physics name="physics" type="ignored"><max_step_size>.002</max_step_size><real_time_factor>1</real_time_factor></physics>'
    for filename,cls in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:s+=f'<plugin filename="gz-sim-{filename}-system" name="gz::sim::systems::{cls}"/>'
    s+='<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>'
    s+='<scene><ambient>.6 .6 .6 1</ambient><background>.025 .045 .075 1</background><shadows>true</shadows></scene>'
    s+='<light name="key" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>.9 .9 .9 1</diffuse><specular>.15 .15 .15 1</specular><direction>-.25 .2 -1</direction><cast_shadows>true</cast_shadows></light>'
    s+=fixed('floor',box('17 17 .1'),'0 0 -.05 0 0 0','.075 .11 .17 1',True)
    for i in range(-8,9):
        s+=fixed(f'grid_x_{i}',box('.015 16 .006'),f'{i} 0 .004 0 0 0','.14 .19 .26 1')
        s+=fixed(f'grid_y_{i}',box('16 .015 .006'),f'0 {i} .004 0 0 0','.14 .19 .26 1')
    for name,size,pose in [('north','16 .2 .5','0 8 .25 0 0 0'),('south','16 .2 .5','0 -8 .25 0 0 0'),('east','.2 16 .5','8 0 .25 0 0 0'),('west','.2 16 .5','-8 0 .25 0 0 0')]:s+=fixed(name,box(size),pose,'.22 .3 .4 1',True)
    s+=robot('red',' .86 .12 .19 1',-4,-2,0)+robot('blue','.08 .36 .88 1',4,2,pi)
    for name,color in [('red','1 .29 .2 1'),('blue','.2 .7 1 1')]:
        for i in range(12):s+=fixed(f'bullet_{name}_{i}','<sphere><radius>.09</radius></sphere>',f'0 0 {-10-i} 0 0 0',color)
        for i in range(2):s+=fixed(f'hp_{name}_{i}',box('.27 .13 .09'),f'0 0 {-30-i} 0 0 0','.2 1 .6 1')
    s+='<model name="observer"><static>true</static><pose>0 0 17 0 1.57079632679 -1.57079632679</pose><link name="link"><sensor name="overview" type="camera"><always_on>true</always_on><update_rate>20</update_rate><topic>/duel/camera</topic><camera><horizontal_fov>1.03</horizontal_fov><image><width>960</width><height>960</height><format>R8G8B8</format></image><clip><near>.1</near><far>60</far></clip></camera></sensor></link></model>'
    s+='</world></sdf>'
    p=ROOT/'gazebo/worlds/duel.sdf';p.parent.mkdir(parents=True,exist_ok=True);p.write_text(s,encoding='utf-8');print(p)
if __name__=='__main__':main()
