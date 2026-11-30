"""Original MuJoCo tabletop with one tool-mounted RGB camera.

Robot poses are imposed kinematically; free tabletop objects use MuJoCo contact
physics. Masses, motor dynamics and collision shapes are schematic.
"""
import math
import xml.etree.ElementTree as ET
from .core import LIMITS
from .kinematics import ORIGINS


def numbers(values):
    return ' '.join(str(value) for value in values)


def scene_xml():
    root = ET.Element('mujoco',model='cobot_point_search_tabletop')
    ET.SubElement(root,'compiler',angle='radian',eulerseq='XYZ')
    ET.SubElement(root,'option',timestep='.005',gravity='0 0 -9.81')
    visual = ET.SubElement(root,'visual')
    ET.SubElement(visual,'global',offwidth='640',offheight='480',cameraid='0')
    ET.SubElement(visual,'quality',shadowsize='2048')
    world = ET.SubElement(root,'worldbody')
    ET.SubElement(world,'light',pos='0 -.2 1.5',diffuse='.9 .9 .9')
    ET.SubElement(world,'geom',type='plane',size='2 2 .01',rgba='.1 .15 .1 1')
    ET.SubElement(world,'geom',name='table',type='box',pos='0 -.15 .13',size='.6 .45 .02',rgba='.65 .58 .42 1')
    body = ET.SubElement(world,'body',name='robot_base')
    ET.SubElement(body,'geom',type='cylinder',size='.05 .03',contype='0',conaffinity='0',rgba='.2 .3 .2 1')
    for index,(xyz,rpy) in enumerate(ORIGINS):
        cursor = [0.0]*3
        for axis in range(3):
            end = list(cursor)
            end[axis] += xyz[axis]/1000
            if end != cursor:
                ET.SubElement(body,'geom',type='capsule',fromto=numbers(cursor+end),size='.018',contype='0',conaffinity='0',rgba='.65 .8 .65 1')
            cursor = end
        body = ET.SubElement(body,'body',name=f'link{index+1}',pos=numbers(value/1000 for value in xyz),euler=numbers(rpy))
        limit = math.radians(LIMITS[index])
        ET.SubElement(body,'joint',name=f'J{index+1}',axis='0 0 1',range=numbers((-limit,limit)),damping='1')
        ET.SubElement(body,'geom',type='sphere',size='.023',mass='.1',contype='0',conaffinity='0',rgba='.4 .4 .4 1')
    # Vision camera mount is Rx(-90°). MuJoCo looks down -Z with image-up +Y.
    ET.SubElement(body,'camera',name='wrist_rgb',pos='0 0 0',euler=f'{math.pi/2} 0 0',fovy='60')
    # Targets are deliberately arranged with blue outside the initial right edge.
    targets = (('red',(.14,-.22,.18),'1 .05 .05 1','box'),
               ('blue',(-.33,-.15,.18),'.05 .1 1 1','sphere'),
               ('green',(.06,.03,.18),'.05 .9 .15 1','cylinder'))
    for name,position,color,shape in targets:
        target = ET.SubElement(world,'body',name=f'{name}_object',pos=numbers(position))
        ET.SubElement(target,'freejoint')
        size = '.021 .021 .025' if shape=='box' else '.024 .025' if shape=='cylinder' else '.025'
        ET.SubElement(target,'geom',name=f'{name}_target',type=shape,size=size,mass='.06',rgba=color,friction='.8 .02 .002')
    return ET.tostring(root,encoding='unicode')


class Tabletop:
    def __init__(self):
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_string(scene_xml())
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model,height=240,width=320)
        self.pose = (0,)*6
        for _ in range(100):
            self.step(self.pose)

    def step(self,pose):
        self.pose = tuple(pose)
        for index,value in enumerate(self.pose):
            self.data.qpos[index] = math.radians(value)
            self.data.qvel[index] = 0
        self.mj.mj_step(self.model,self.data)
        # Impose the robot's test pose while leaving free-object physics active.
        for index,value in enumerate(self.pose):
            self.data.qpos[index] = math.radians(value)
            self.data.qvel[index] = 0
        self.mj.mj_forward(self.model,self.data)

    def render(self,pose):
        for _ in range(10):
            self.step(pose)
        self.renderer.update_scene(self.data,camera='wrist_rgb')
        return self.renderer.render()

    def close(self):
        self.renderer.close()


def color_targets(rgb):
    """Image-only segmentation for the colored-target test, no simulator poses."""
    import cv2
    masks = {
        'red target': (rgb[:,:,0]>140)&(rgb[:,:,1]<100)&(rgb[:,:,2]<100),
        'blue target': (rgb[:,:,2]>140)&(rgb[:,:,0]<100)&(rgb[:,:,1]<120),
        'green target': (rgb[:,:,1]>140)&(rgb[:,:,0]<100)&(rgb[:,:,2]<120),
    }
    height,width = rgb.shape[:2]
    detected = []
    for label,mask in masks.items():
        contours,_ = cv2.findContours(mask.astype('uint8')*255,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour)<60:
                continue
            x,y,w,h = cv2.boundingRect(contour)
            detected.append({'label':label,'score':1.0,'box':[x/width,y/height,w/width,h/height]})
    return detected
