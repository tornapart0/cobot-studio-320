"""Optional MuJoCo + OpenCV integration check. Uses rendered RGB only.

Run in the isolated camera runtime with PYTHONPATH=. No physical camera/USB I/O.
"""
from cobot_studio.tabletop import Tabletop,color_targets
from cobot_studio.search import SearchSession
import cv2
scene=Tabletop()
assert scene.model.ncam == 1
from cobot_studio.follow import FollowMapper
from cobot_studio.mirror import HandSample
mapper=FollowMapper(HandSample(0,(.5,.5,-1,0,0,0),1,'Right'),(0,)*6,mount_rpy=(-90,0,0))
for check_pose in ((0,)*6,(10,-20,30,-10,15,5)):
 scene.step(check_pose)
 position,orientation=mapper.camera_pose(check_pose)
 for actual,expected in zip(scene.data.cam_xpos[0],position):
  assert abs(actual-expected/1000)<1e-8
 for row in range(3):
  for column in range(3):
   expected=orientation[row][column]*(1 if column==0 else -1)
   assert abs(scene.data.cam_xmat[0][row*3+column]-expected)<1e-8
pose=(0,)*6
initial=color_targets(scene.render(pose))
print('initial labels',[item['label'] for item in initial],flush=True)
assert not any(item['label']=='blue target' for item in initial)
session=SearchSession(pose,(1,0),0,mount_rpy=(-90,0,0))
session.hardware=True
last_packet=None
for step in range(220):
 now=step*.1
 rgb=scene.render(pose)
 packet={'captured_at':now,'objects_at':now,'object_model':True,'aspect_ratio':4/3,'objects':color_targets(rgb)}
 pose=session.target(packet,now,pose=pose)
 last_packet=packet
 if session.state=='choose':break
print('search',session.state,step,[item['label'] for item in session.candidates],flush=True)
assert session.state=='choose'
index=next(index for index,item in enumerate(session.candidates) if item['label']=='blue target')
session.confirm(index,last_packet,now)
for step in range(220):
 now+=.1
 rgb=scene.render(pose)
 packet={'captured_at':now,'objects_at':now,'object_model':True,'aspect_ratio':4/3,'objects':color_targets(rgb)}
 pose=session.target(packet,now,pose=pose)
 if session.state=='aligned':break
print('center',session.state,step,session.selected,flush=True)
assert session.state=='aligned'
scene.close()
