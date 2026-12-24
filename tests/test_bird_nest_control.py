import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1] / "scripts/control"))
from bird_nest_core import (Action, Avoidance, Observation, WHEELS, image_risk, polygon_box_overlap,
                           predicted_tracks, project, tf_world, transform, wheel_clearance, wheel_geometry)
from bird_nest_core import sphere_bounds, ground_relative_height, clip_image_lines, interpolate_frames, interpolate_positions, project_box


class GeometryTests(unittest.TestCase):
    def test_camera_and_bird_poses_interpolate_across_slow_frames(self):
        a,b = np.eye(4),np.eye(4)
        b[:3,3] = [2,0,0]
        b[:3,:3] = [[0,-1,0],[1,0,0],[0,0,1]]
        camera = interpolate_frames([(1.,{"cam":a}),(2.78,{"cam":b})],1.89)["cam"]
        np.testing.assert_allclose(camera[:3,3],[1,0,0])
        np.testing.assert_allclose(camera[:3,:3].T@camera[:3,:3],np.eye(3),atol=1e-12)
        np.testing.assert_allclose(camera[:3,0],[math.sqrt(.5),math.sqrt(.5),0.])
        points = interpolate_positions([(1.,{0:np.array([8.,1.,0.])}),(2.78,{0:np.array([8.,-1.,0.])})],1.89)
        np.testing.assert_allclose(points[0],[8,0,0],atol=1e-12)
        self.assertIsNone(interpolate_frames([(1.,{"cam":a}),(5.,{"cam":b})],3.))

    def test_projected_nest_box_uses_world_bounds_and_clips_at_the_image_edge(self):
        box = project_box(np.array([5.,3.55,0.]),[.2,.2,.2],np.eye(4),640,480,math.pi/4)
        self.assertIsNone(box)
        box = project_box(np.array([5.,3.55,0.]),[.2,.2,.2],np.eye(4),640,480,math.pi/3)
        self.assertEqual(box[0],0)
        self.assertIsNone(project_box(np.array([-3.,0,0]),[.2,.2,.2],np.eye(4),640,480,1.))

    def frames(self):
        frames = {"chassis":transform([0,0,0],[math.sqrt(.5),0,0,math.sqrt(.5)])}
        for name,x,y,z in ((WHEELS[0],1.347,.951,.692),(WHEELS[1],1.347,-.951,.692),
                           (WHEELS[2],-1.365,.907,.889),(WHEELS[3],-1.365,-.907,.889)):
            frames[name] = transform([x,y,z],[math.sqrt(.5),0,0,math.sqrt(.5)])
        return frames

    def test_world_root_is_not_machine_odom(self):
        frames = tf_world({"root":"chassis","root_translation":"60 -80 3", "root_rotation_wxyz":"1 0 0 0"},[])
        np.testing.assert_allclose(frames["chassis"][:3,3],[80,60,3])
        np.testing.assert_allclose(-frames["chassis"][:3,1],[1,0,0])

    def test_projection_flu_and_behind_camera(self):
        pixels,valid = project([[10,0,0],[10,1,0],[10,0,-1],[-2,0,0]],np.eye(4))
        np.testing.assert_allclose(pixels[0],[640,360])
        self.assertLess(pixels[1,0],640)
        self.assertGreater(pixels[2,1],360)
        self.assertEqual(valid.tolist(),[True,True,True,False])

    def test_spinning_spherical_disc_bounds_do_not_expand(self):
        pose = transform([0,0,1.], [math.cos(.7),math.sin(.7),0,0])
        bounds = sphere_bounds(pose,[0,0,0],.285)
        self.assertAlmostEqual(bounds[:,2].min(),.715)
        self.assertAlmostEqual(bounds[:,2].max(),1.285)

    def test_camera_overlays_stay_inside_image(self):
        lines = clip_image_lines(np.array([[-50.,30],[50,30],[150,30]]),[True]*3,100,60)
        self.assertEqual(len(lines),1)
        np.testing.assert_allclose(lines[0],[[0,30],[50,30],[99,30]])
        self.assertEqual(clip_image_lines(np.array([[-50.,-1],[150,-1]]),[True]*2,100,60),[])
        self.assertEqual(clip_image_lines(np.array([[20.,30],[50,30]]),[False,True],100,60),[])

    def test_clipping_does_not_join_disconnected_segments(self):
        points = np.array([[10.,10],[110,10],[110,50],[10,50]])
        lines = clip_image_lines(points,[True]*4,100,60)
        self.assertEqual(len(lines),2)
        np.testing.assert_allclose(lines[0],[[10,10],[99,10]])
        np.testing.assert_allclose(lines[1],[[99,50],[10,50]])

    def test_rear_wheels_control_straddle_clearance(self):
        wheels = wheel_geometry(self.frames(),{})
        self.assertAlmostEqual(wheel_clearance(wheels,[-1.365,0,0]),.907-.29-.19)
        self.assertLess(wheel_clearance(wheels,[-1.365,.9,0]),0)
        self.assertGreater(wheel_clearance(wheels,[20,.9,0]),15)

    def test_working_height_follows_local_sloping_ground(self):
        wheels = wheel_geometry(self.frames(),{})
        for wheel in wheels:
            x,y = wheel["center"][:2]
            wheel["ground"] = 1.5+0.04*x-0.02*y
        points = [[-4,0,1.5-.16-.05],[-4,2,1.5-.16-.04-.05]]
        self.assertAlmostEqual(ground_relative_height(points,wheels),-.05)

    def test_wheel_paths_hit_offset_nest_but_not_centered_nest(self):
        frames = self.frames()
        camera = transform([2.02,0,1.85],[math.cos(math.pi/30),0,math.sin(math.pi/30),0])
        tracks = predicted_tracks(frames,wheel_geometry(frames,{}),1.,0.)
        for lateral,expected in ((.9,True),(0,False),(-.9,True)):
            pixel,valid = project([[10,lateral,.055]],camera)
            x,y = pixel[0]
            self.assertTrue(valid[0])
            self.assertEqual(image_risk(tracks,camera,[x-10,y-7,x+10,y+7]),expected)

    def test_curving_path_changes_projection(self):
        frames = self.frames()
        wheels = wheel_geometry(frames,{})
        straight = predicted_tracks(frames,wheels,1.,0.)[0][1]
        curved = predicted_tracks(frames,wheels,1.,.08)[0][1]
        self.assertGreater(curved[0,-1,1]-straight[0,-1,1],3)

    def test_polygon_box_overlap_includes_enclosure_and_rejects_separation(self):
        square = np.array([[0,0],[10,0],[10,10],[0,10]])
        self.assertTrue(polygon_box_overlap(square,[2,2,3,3]))
        self.assertFalse(polygon_box_overlap(square,[12,2,13,3]))


class PolicyTests(unittest.TestCase):
    def observation(self, **kw):
        defaults = dict(time=0.,x=0.,y=0.,heading=0.,speed=0.,nest_x=12.,nest_y=.9,
            front_gap=15.,rear_clearance=-17.,disc_clearance=-.11,disc_height=0.,wheel_clearance=5.)
        defaults.update(kw)
        return Observation(**defaults)

    def test_detection_requires_actual_image_overlap(self):
        p = Avoidance(0,0,0,0)
        p.update(self.observation(detected=True))
        self.assertEqual(p.phase,"CRUISING")
        p.update(self.observation(detected=True,image_collision=True))
        self.assertEqual(p.phase,"CENTERING")

    def test_missing_or_late_detection_stops(self):
        p = Avoidance(0,0,0,0)
        with self.assertRaisesRegex(RuntimeError,"no camera-confirmed"):
            p.update(self.observation(x=7.))
        with self.assertRaisesRegex(RuntimeError,"too late"):
            p.update(self.observation(x=6.,detected=True,image_collision=True))

    def test_wheel_margin_is_enforced(self):
        with self.assertRaisesRegex(RuntimeError,"wheel clearance"):
            Avoidance(0,0,0,0).update(self.observation(wheel_clearance=.15))

    def test_full_stop_lift_pass_lower_return_resume_order(self):
        p = Avoidance(0,0,0,0)
        p.update(self.observation(detected=True,image_collision=True))
        a = p.update(self.observation(time=10,x=13,y=.9,front_gap=1.8,speed=.8))
        self.assertEqual(p.phase,"STOPPING")
        self.assertTrue(a.brake)
        a = p.update(self.observation(time=11,x=13,y=.9,front_gap=1.5))
        self.assertEqual((p.phase,a.hitch),("LIFTING",1.))
        a = p.update(self.observation(time=14,x=13,y=.9,front_gap=1.5,disc_clearance=.7,disc_height=.81))
        self.assertEqual(p.phase,"PASSING_RAISED")
        self.assertGreater(a.speed,0)
        a = p.update(self.observation(time=20,x=18,y=.9,front_gap=-5,rear_clearance=.9,disc_clearance=.7,disc_height=.81))
        self.assertEqual((p.phase,a.hitch),("LOWERING",0.))
        self.assertTrue(a.brake)
        p.update(self.observation(time=23,x=18,y=.9,rear_clearance=.9,disc_height=.05))
        self.assertEqual(p.phase,"RETURNING_TO_LINE")
        p.update(self.observation(time=36,x=28,y=0,rear_clearance=11,working=True,worked_area=10))
        self.assertEqual(p.phase,"RESUMING")
        a = p.update(self.observation(time=41,x=34,y=0,rear_clearance=17,working=True,worked_area=20))
        self.assertEqual(p.phase,"COMPLETE")
        self.assertTrue(a.brake)

    def test_return_requires_original_line_and_heading(self):
        for y,yaw in ((.9,0),(0,.1)):
            p = Avoidance(0,0,0,0)
            p.phase,p.entered = "RETURNING_TO_LINE",0.
            p.plan_start,p.plan_length = 18.,8.
            p.update(self.observation(time=20,x=29,y=y,heading=yaw))
            self.assertEqual(p.phase,"RETURNING_TO_LINE")
            with self.assertRaisesRegex(RuntimeError,"original swath"):
                p.update(self.observation(time=31,x=29,y=y,heading=yaw))

    def test_side_nest_stops_and_lifts_without_changing_rows(self):
        p = Avoidance(0,0,0,0,straddle=False)
        samples = [
            dict(time=0,x=6,front_gap=8,speed=1.6),
            dict(time=1,x=13,front_gap=2.1,speed=1.6),
            dict(time=2,x=13.8,front_gap=1.4,speed=0),
            dict(time=5,x=13.8,front_gap=1.4,disc_clearance=.65,disc_height=.8),
            dict(time=11,x=19,rear_clearance=.9,disc_clearance=.65,disc_height=.8),
            dict(time=14,x=19,rear_clearance=.9,disc_height=.05),
            dict(time=20,x=25,rear_clearance=6,working=True,worked_area=10),
        ]
        actions = [p.update(self.observation(nest_y=2.3,wheel_clearance=.65,**s)) for s in samples]
        self.assertEqual([e["phase"] for e in p.events],
            ["STOPPING","LIFTING","PASSING_RAISED","LOWERING","RESUMING","COMPLETE"])
        self.assertTrue(actions[1].brake)
        self.assertEqual(actions[2].hitch,1.)
        self.assertEqual(actions[4].hitch,0.)
        self.assertTrue(all(a.turn == 0. for a in actions))

    def test_smooth_return_from_either_side(self):
        for offset in (-.9,.9):
            p = Avoidance(0,0,0,0)
            p.phase,p.entered,p.detected = "LOWERING",0.,True
            x,y,yaw,t = 18.,offset,0.,2.
            turns = []
            while p.phase != "COMPLETE" and t < 35:
                a = p.update(self.observation(time=t,x=x,y=y,heading=yaw,
                    speed=.8,rear_clearance=x-17,disc_height=.05,working=True,worked_area=x*4))
                turns.append(a.turn)
                dt = .02
                yaw += a.turn*dt
                x += a.speed*math.cos(yaw)*dt
                y += a.speed*math.sin(yaw)*dt
                t += dt
            self.assertEqual(p.phase,"COMPLETE")
            self.assertLess(abs(y),.10)
            self.assertLess(abs(yaw),.04)
            self.assertLess(min(turns),-.01)
            self.assertGreater(max(turns),.01)

    def test_failed_lift_never_advances(self):
        p = Avoidance(0,0,0,0)
        p.phase,p.entered = "LIFTING",0.
        a = p.update(self.observation(time=3,disc_clearance=.3,disc_height=.5))
        self.assertEqual(a.speed,0)
        with self.assertRaisesRegex(RuntimeError,"hitch did not"):
            p.update(self.observation(time=15))

    def test_lift_start_retains_margin_above_crossing_threshold(self):
        p = Avoidance(0,0,0,0)
        p.phase,p.entered = "LIFTING",0.
        p.update(self.observation(time=3,disc_clearance=.37,disc_height=.7))
        self.assertEqual(p.phase,"LIFTING")
        p.update(self.observation(time=4,disc_clearance=.40,disc_height=.7))
        self.assertEqual(p.phase,"PASSING_RAISED")
        with self.assertRaisesRegex(RuntimeError,"lost safe clearance"):
            p.update(self.observation(time=5,disc_clearance=.35,disc_height=.7))

    def test_centering_plan_straightens_before_front_wheels(self):
        p = Avoidance(0,0,0,0)
        x,y,yaw,t = 0.,0.,0.,0.
        p.update(self.observation(detected=True,image_collision=True))
        while x < 9.5:
            a = p.update(self.observation(time=t,x=x,y=y,heading=yaw,speed=.8))
            dt = .02
            yaw += a.turn*dt
            x += a.speed*math.cos(yaw)*dt
            y += a.speed*math.sin(yaw)*dt
            t += dt
        self.assertLess(abs(y-.9),.10)
        self.assertLess(abs(yaw),.055)


if __name__ == "__main__":
    unittest.main()
