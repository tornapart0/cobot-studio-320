import math
import threading
import unittest
from unittest.mock import patch
from cobot_studio.search import PointingTracker, SearchSession
from cobot_studio.hardware import Controller
from test_sequential import SingleJointArm


def frame(now, found=False):
    points = [[.5,.5,0] for _ in range(21)]
    points[8] = [.7,.5,0]
    return {'captured_at':now,'objects_at':now,'object_model':True,'confidence':.99,
            'extensions':[0,1,0,0,0],'landmarks':points,'aspect_ratio':4/3,
            'objects':[{'label':'cup','score':.9,'box':[.7,.4,.15,.2]}] if found else []}


class SearchTests(unittest.TestCase):
    def test_point_requires_stable_fresh_gesture(self):
        tracker = PointingTracker()
        self.assertFalse(tracker.update(frame(0),0))
        self.assertFalse(tracker.update(frame(.2),.2))
        self.assertTrue(tracker.update(frame(.6),.6))
        self.assertEqual(tracker.direction,(1,0))
        self.assertFalse(tracker.update(frame(.6),1))

    def test_direction_is_frozen_and_sweep_is_bounded(self):
        session = SearchSession((0,)*6,(1,0),0)
        original_bearing = session.bearing
        for i in range(400):
            now = i/10
            q = session.target(frame(now),now)
        self.assertEqual(session.bearing,original_bearing)
        self.assertIn(session.state,('not_found','searching'))
        self.assertTrue(all(abs(value)<=30 for value in q))
        self.assertGreater(max(abs(value) for value in q),1)

    def test_candidates_pause_until_confirmation_and_center_in_preview(self):
        session = SearchSession((0,)*6,(1,0),0)
        for now in (0,.2,.5):
            session.target(frame(now,True),now)
        self.assertEqual(session.state,'choose')
        pose = tuple(session.filtered)
        self.assertEqual(session.target(frame(.6,True),.6),pose)
        session.confirm(0,frame(.6,True),.6)
        for i in range(300):
            now = .7+i/10
            session.target(frame(now,True),now)
            if session.state=='aligned': break
        self.assertEqual(session.state,'aligned')

    def test_wrong_side_people_and_stale_detections_do_not_select(self):
        session = SearchSession((0,)*6,(1,0),0)
        packet = frame(0,True)
        packet['objects'][0]['box']=[.05,.4,.1,.1]
        self.assertEqual(session.candidate_objects(packet,(0,)*6),[])
        packet['objects'][0]['label']='person'
        self.assertEqual(session.candidate_objects(packet,(0,)*6),[])
        packet['objects_at']=-1
        with self.assertRaisesRegex(ValueError,'stale'):
            session.target(packet,0)

    def test_confirmed_target_loss_and_ambiguity_fail(self):
        session = SearchSession((0,)*6,(1,0),0)
        for now in (0,.2,.5): session.target(frame(now,True),now)
        with self.assertRaisesRegex(ValueError,'lost'):
            session.confirm(0,frame(.6),.6)
        packet=frame(.6,True)
        packet['objects']*=2
        with self.assertRaisesRegex(ValueError,'ambiguous'):
            session.confirm(0,packet,.6)

    def test_live_search_continues_without_hand_and_stops_on_candidates(self):
        controller=Controller(SingleJointArm)
        controller.connect('/dev/cu.fake')
        clock=[0]
        def now():
            clock[0]+=.025
            return clock[0]
        class Camera:
            def packet(self):
                packet=frame(clock[0],clock[0]>1)
                packet.pop('landmarks')
                return packet,None
        session=SearchSession((0,)*6,(1,0),0)
        with patch('cobot_studio.hardware.time.monotonic',side_effect=now):
            controller.search(session,Camera(),threading.Event())
        self.assertEqual(session.state,'choose')
        self.assertTrue(controller.robot.stopped)
        self.assertGreater(len(controller.robot.sent),0)
        previous=[0]*6
        for joint,value,speed in controller.robot.sent:
            self.assertLessEqual(abs(value-previous[joint-1]),.50001)
            previous[joint-1]=value

    def test_simulated_input_is_blocked_from_real_serial_control(self):
        controller=Controller(SingleJointArm)
        controller.connect('/dev/cu.fake')
        class Camera:
            simulation=True
        with self.assertRaisesRegex(ValueError,'Simulated camera'):
            controller.search(SearchSession((0,)*6,(1,0),0),Camera(),threading.Event())
        self.assertEqual(controller.robot.sent,[])

    def test_edge_clipped_candidates_are_not_offered(self):
        session=SearchSession((0,)*6,(1,0),0)
        packet=frame(0,True)
        packet['objects'][0]['box']=[.95,.4,.05,.2]
        self.assertEqual(session.candidate_objects(packet,(0,)*6),[])

    def test_one_camera_frame_cannot_advance_search_twice(self):
        session=SearchSession((0,)*6,(1,0),0)
        session.target(frame(0),0)
        pose=session.target(frame(.1),.1)
        self.assertEqual(session.target(frame(.1),.2),pose)
