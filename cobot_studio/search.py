"""Pointing, bounded wrist-camera search and confirmed object centering.

A pointing gesture supplies an approximate image-plane search direction.
All outputs are joint targets. Gripper and Cartesian approach are outside this module.
"""
import math
from .core import angles, LIMITS
from .follow import FollowMapper, solve, transpose
from .kinematics import forward, apply
from .mirror import HandSample

PICKABLE = {'bottle', 'cup', 'bowl', 'banana', 'apple', 'orange', 'book',
            'cell phone', 'remote', 'scissors', 'spoon', 'fork', 'knife',
            'toothbrush', 'mouse', 'sports ball', 'teddy bear',
            'red target', 'blue target', 'green target'}


def unit(vector):
    length = math.sqrt(sum(value * value for value in vector))
    if length < 1e-8:
        raise ValueError('Pointing direction is unclear.')
    return tuple(value / length for value in vector)


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def fresh_frame(packet, now):
    if not packet or not math.isfinite(packet.get('captured_at', float('nan'))):
        raise ValueError('Start the wrist camera first.')
    age_limit = 2.0 if packet.get('simulation') else .35
    if not 0 <= now - packet['captured_at'] <= age_limit:
        raise ValueError('Camera frames are stale. Search stopped.')
    return packet


class PointingTracker:
    def __init__(self):
        self.direction = None
        self.started = None
        self.last_stamp = None
        self.ready = False

    def update(self, packet, now):
        self.ready = False
        try:
            fresh_frame(packet, now)
            points = packet.get('landmarks', ())
            extensions = packet.get('extensions', ())
            if (packet.get('confidence', 0) < .8 or len(points) != 21 or len(extensions) != 5
                    or extensions[1] < .7 or any(value > .35 for value in extensions[2:])):
                raise ValueError('Extend your index finger and curl the other fingers.')
            aspect = packet.get('aspect_ratio', 4/3)
            dx = (points[8][0] - points[5][0]) * aspect
            dy = points[8][1] - points[5][1]
            if not all(math.isfinite(value) for value in (dx, dy)) or math.hypot(dx, dy) < .04:
                raise ValueError('Point sideways clearly so the direction is visible.')
            direction = unit((dx, dy))
            stamp = packet['captured_at']
            if self.direction is None or sum(a*b for a,b in zip(direction,self.direction)) < .95:
                self.started = stamp
            self.direction = direction
            self.last_stamp = stamp
            self.ready = stamp - self.started >= .5
        except (ValueError, TypeError, IndexError):
            self.direction = None
            self.started = None
        return self.ready


def objects(packet):
    result = []
    for detected in packet.get('objects', ()):
        box = detected.get('box', ())
        if (detected.get('label') not in PICKABLE or detected.get('score', 0) < .55
                or len(box) != 4 or not all(math.isfinite(value) for value in box)):
            continue
        x, y, width, height = box
        if min(x, y) < 0 or min(width, height) <= 0 or x+width > 1.001 or y+height > 1.001:
            continue
        result.append(dict(detected))
    return result


def overlap(a, b):
    x = max(0, min(a[0]+a[2],b[0]+b[2])-max(a[0],b[0]))
    y = max(0, min(a[1]+a[3],b[1]+b[3])-max(a[1],b[1]))
    intersection = x*y
    return intersection/(a[2]*a[3]+b[2]*b[3]-intersection) if intersection else 0


class SearchSession:
    def __init__(self, anchor, direction, now, mount_rpy=(0,0,0), mount_xyz=(0,0,0), image_rotation=0):
        self.anchor = angles(anchor)
        self.direction = unit(direction)
        if len(self.direction) != 2:
            raise ValueError('Expected a horizontal and vertical search direction.')
        neutral = HandSample(now, (.5,.5,math.log(.2),0,0,0), .99, 'Right')
        self.mapper = FollowMapper(neutral, self.anchor, mount_rpy=mount_rpy,
                                   mount_xyz=mount_xyz, image_rotation=image_rotation, center_only=True)
        _, orientation = self.mapper.camera_pose(self.anchor)
        self.origin_orientation = orientation
        tilt = math.tan(math.radians(25))
        self.bearing = apply(orientation, unit((self.direction[0]*tilt,self.direction[1]*tilt,1)))
        self.state = 'searching'
        self.status = 'Searching the indicated side · maximum camera turn 25°'
        self.candidates = []
        self.selected = None
        self.last_time = None
        self.last_frame_at = None
        self.started = now
        self.stable_since = None
        self.aligned_since = None
        self.previous_candidates = []
        self.previous_detection_stamp = None
        self.hardware = False
        self.filtered = list(self.anchor)
        self.max_rate = 12.0

    def candidate_objects(self, packet, pose):
        _, orientation = self.mapper.camera_pose(pose)
        fy = 1/(2*math.tan(math.radians(30)))
        result = []
        for detected in objects(packet):
            x,y,width,height = detected['box']
            if min(x,y) < .01 or x+width > .99 or y+height > .99:
                continue
            ray = unit(((x+width/2-.5)*packet.get('aspect_ratio',4/3)/fy,
                        (y+height/2-.5)/fy,1))
            world_ray = apply(orientation,ray)
            initial_ray = apply(transpose(self.origin_orientation),world_ray)
            along = sum(a*b for a,b in zip(initial_ray[:2],self.direction))
            # Search a broad indicated-side sector; a monocular point is approximate.
            if along > .05 and along >= .5*math.hypot(*initial_ray[:2]) and initial_ray[2] > .25:
                result.append(detected)
        return result

    def confirm(self, index, packet, now):
        fresh_frame(packet, now)
        if self.state != 'choose' or not 0 <= index < len(self.candidates):
            raise ValueError('Select one of the detected candidates first.')
        self.selected = self.candidates[index]
        self.selected = self.match_selected(packet)
        self.state = 'centering'
        self.started = now
        self.last_time = None
        self.aligned_since = None
        self.last_frame_at = None
        self.mapper.anchor = tuple(self.filtered)
        self.mapper.filtered = list(self.filtered)
        self.mapper.last_time = None
        self.status = f"Centering confirmed {self.selected['label']}"

    def match_selected(self, packet):
        matches = [(overlap(self.selected['box'],item['box']),item) for item in objects(packet)
                   if item['label'] == self.selected['label']]
        matches.sort(key=lambda pair:pair[0],reverse=True)
        if not matches or matches[0][0] < .25:
            raise ValueError('Selected object lost. Stop and select it again.')
        if len(matches)>1 and matches[0][0]-matches[1][0] < .15:
            raise ValueError('Object identity is ambiguous. Stop and select it again.')
        return matches[0][1]

    def target(self, packet, now, pose=None):
        fresh_frame(packet, now)
        detected_at = packet.get('objects_at',packet['captured_at'])
        age_limit = 2.0 if packet.get('simulation') else .35
        if not math.isfinite(detected_at) or not 0 <= now-detected_at <= age_limit:
            raise ValueError('Object detections are stale. Search stopped.')
        if not packet.get('object_model'):
            raise ValueError('Install object recognition, then restart the camera.')
        q = angles(pose if pose is not None else self.filtered)
        if self.state not in ('searching','centering'):
            return q
        if packet['captured_at'] == self.last_frame_at:
            return tuple(self.filtered) if self.hardware else q
        self.last_frame_at = packet['captured_at']
        if now-self.started > 45:
            self.state = 'not_found'
            self.status = 'Search timed out. Point again or adjust the starting pose.'
            return q
        dt = 0 if self.last_time is None else max(0,min(.1,now-self.last_time))
        self.last_time = now
        if self.state == 'centering':
            self.selected = self.match_selected(packet)
            x,y,width,height = self.selected['box']
            sample = HandSample(packet['captured_at'],(x+width/2,y+height/2,math.log(.2),0,0,0),.99,'Right',aspect_ratio=packet.get('aspect_ratio',4/3))
            self.mapper.hardware = self.hardware
            self.mapper.max_rate = self.max_rate
            result = self.mapper.target(sample,now,pose=q if self.hardware else None)
            if self.hardware:
                centered = math.hypot(x+width/2-.5,y+height/2-.5) < .025
            else:
                point,direction = self.mapper.observation(sample,self.mapper.anchor)
                projected = self.mapper.project(point,direction,result,sample.aspect_ratio)
                centered = math.hypot(projected[0]-.5,projected[1]-.5) < .025
            self.aligned_since = (self.aligned_since or now) if centered else None
            if self.aligned_since is not None and now-self.aligned_since >= .5:
                self.state = 'aligned'
                self.status = f"{self.selected['label']} centered · pickup position and gripper pending"
            self.filtered = list(result)
            return result
        # Freeze candidate detections only after consistent observations on new frames.
        candidates = self.candidate_objects(packet,q if self.hardware else self.anchor)
        detection_stamp = packet.get('objects_at',packet['captured_at'])
        if candidates and detection_stamp != self.previous_detection_stamp:
            consistent = any(a['label']==b['label'] and overlap(a['box'],b['box'])>.4
                             for a in candidates for b in self.previous_candidates)
            if not consistent:
                self.stable_since = detection_stamp
            self.previous_candidates = candidates
            self.previous_detection_stamp = detection_stamp
            if self.stable_since is not None and detection_stamp-self.stable_since >= .4:
                self.candidates = candidates
                self.state = 'choose'
                self.status = 'Candidate objects found. Select one and confirm to center it.'
                return q
        elif not candidates:
            self.previous_candidates = []
            self.stable_since = None
        _, orientation = self.mapper.camera_pose(q)
        inverse = transpose(orientation)
        goal = apply(inverse,self.bearing)
        error = cross((0,0,1),goal)
        if math.acos(max(-1,min(1,goal[2]))) < math.radians(1):
            self.state = 'not_found'
            self.status = 'End of search sweep. No stable candidate found on this side.'
            return q
        _, axes, _ = forward(q)
        columns = [apply(inverse,axis) for axis in axes]
        normal = [[sum(axis[i]*axis[k] for axis in columns)+(.03 if i==k else 0)
                   for k in range(3)] for i in range(3)]
        solution = solve(normal,[value*1.5 for value in error])
        velocity = [math.degrees(sum(axis[i]*solution[i] for i in range(3))) for axis in columns]
        scale = max(1,max(abs(value) for value in velocity)/self.max_rate)
        base = self.filtered if self.hardware else q
        result = []
        for joint in range(6):
            desired = base[joint]+velocity[joint]*dt/scale
            if self.hardware:
                desired = max(q[joint]-.5,min(q[joint]+.5,desired))
            # Limit each joint's search excursion as well as its absolute range.
            desired = max(self.anchor[joint]-30,min(self.anchor[joint]+30,desired))
            result.append(max(-LIMITS[joint],min(LIMITS[joint],desired)))
        self.filtered = list(angles(result))
        return tuple(self.filtered)
