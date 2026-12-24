import argparse
import fcntl
import io
import json
import os
import signal
import subprocess
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1] / "scripts/control"))
import record_birds
from bird_field_demo import bird_control_sample, boxes_for_birds, render_birds
from record_bird_cinema import FullFilmFlock, TAKEOFF_DELAYS
from bird_headland import HeadlandRoute, HeadlandTurn, NEST_DEPTH_M, field_end_east
from bird_obstacles import BIRD_REQUEST_WORKERS, BirdFlock
from bird_routes import BIRD_ASSETS, BIRD_IDS, BIRD_VARIANTS, FLYING_BIRDS, OUTER_FLOCK, FlockRoutes, bird_motion
from bird_nest_avoidance import BOX_PINK, Demo, attach_harrow, demo_blueprint
from gearbox_client import SensorStream, _CAM_HEADER


class RecordingTests(unittest.TestCase):
    def test_full_film_starts_with_birds_ahead_and_hands_off_without_relocating_them(self):
        flock = FullFilmFlock.__new__(FullFilmFlock)
        flock.opening_origin = np.zeros(2)
        flock.origin = np.array([37.5,0.,0.])
        flock.forward,flock.left = np.eye(2)
        flock.plane = np.zeros(3)
        flock.offsets = {}
        flock.demo = SimpleNamespace(policy=SimpleNamespace(heading=0.))
        flock.routes = FlockRoutes()
        flock.in_bird_pass = False
        positions = np.array([flock.desired(i,0.)[0] for i in range(len(BIRD_IDS))])
        self.assertTrue(np.all(positions[:,0]>0.))
        self.assertGreaterEqual(np.count_nonzero(np.linalg.norm(positions-[2.,0.,0.],axis=1)<=15.),12)
        self.assertTrue(all(flock.motion_variant(i,35.)=="peck" for i in FLYING_BIRDS))
        staged = np.array([flock.desired(i,48.)[0] for i in range(len(BIRD_IDS))])
        flock.begin_bird_pass()
        after = np.array([flock.desired(i,0.)[0] for i in range(len(BIRD_IDS))])
        np.testing.assert_allclose(staged,after)
        self.assertEqual(len(set(TAKEOFF_DELAYS.values())),len(FLYING_BIRDS))
        for i,delay in TAKEOFF_DELAYS.items():
            self.assertEqual(flock.motion_variant(i,delay-.01),"peck")
            self.assertEqual(flock.motion_variant(i,delay),"flap")

    def test_completed_attachment_is_verified_after_a_retried_request(self):
        tractor = Mock()
        tractor.attach.return_value = SimpleNamespace(ok=False,message="`harrow` is already attached to `kubota`")
        tractor.tools.return_value = [{"slave":"harrow","hitch":"rear_three_point"}]
        attach_harrow(tractor)
        tractor.tools.assert_called_once()
        tractor.tools.return_value = [{"slave":"harrow","hitch":"front"}]
        with self.assertRaisesRegex(RuntimeError,"already attached"):
            attach_harrow(tractor)

    def test_added_birds_keep_clear_of_both_rows_and_the_turn(self):
        route = HeadlandRoute(np.zeros(2),np.array([1.,0.]),92.5,4.2)
        for index in range(len(BIRD_IDS)-len(OUTER_FLOCK),len(BIRD_IDS)):
            points = np.array([bird_motion(index,t)[0] for t in np.arange(0.,140.,.1)])
            for row in (route.entry,route.exit):
                self.assertGreater(abs((points[:,:2]-row) @ route.right).min(),5.5)
            self.assertLess((37.5+points[:,0]).max(),route.entry[0]-6.)

    def test_other_attachment_failures_are_not_accepted(self):
        tractor = Mock()
        tractor.attach.return_value = SimpleNamespace(ok=False,message="session refused")
        with self.assertRaisesRegex(RuntimeError,"session refused"):
            attach_harrow(tractor)
        tractor.tools.assert_not_called()

    def test_defaults_include_recording_countdown(self):
        args=record_birds.parser().parse_args([])
        self.assertEqual(args.countdown,10)
        self.assertEqual(args.end_hold,5)
        self.assertEqual(args.rerun_port,9876)

    def test_delay_rejects_negative_and_nonfinite(self):
        for text in ("-1","nan","inf"):
            with self.assertRaises(argparse.ArgumentTypeError):
                record_birds.nonnegative(text)

    def test_only_known_demo_objects_can_be_reset(self):
        record_birds.check_scene([{"id":name} for name in record_birds.ALLOWED])
        self.assertTrue(set(BIRD_IDS)<=record_birds.ALLOWED)
        with self.assertRaisesRegex(RuntimeError,"unrelated"):
            record_birds.check_scene([{"id":"my_tractor"}])

    def test_unrelated_scene_is_not_even_paused(self):
        gb=Mock()
        gb.list.return_value=[{"id":"my_tractor"}]
        demo=SimpleNamespace(gb=gb)
        with self.assertRaisesRegex(RuntimeError,"unrelated"):
            Demo.setup(demo)
        gb.pause.assert_not_called()
        gb.clear.assert_not_called()

    def test_bird_boxes_only_need_camera_intrinsics_and_world_positions(self):
        frame = SimpleNamespace(width=640,height=480,fov_y_rad=1.)
        boxes = list(boxes_for_birds(frame,np.eye(4),{0:np.array([4.,0.,-.18]),2:np.array([-5.,0.,0.])}))
        self.assertEqual(len(boxes),1)
        index,(x1,y1,x2,y2) = boxes[0]
        self.assertEqual(index,0)
        self.assertTrue(x1<320<x2 and y1<240<y2)

    def test_rerun_omits_birds_outside_the_camera_image(self):
        rr = Mock()
        frame = SimpleNamespace(width=640,height=480,fov_y_rad=1.,sim_time_s=5.)
        visible = np.array([4.,0.,0.])
        outside = np.array([3.,20.,0.])
        far = np.array([15.1,0.,0.])
        self.assertEqual(len(render_birds(rr,frame,np.eye(4),{0:visible,1:outside,2:far})),1)
        np.testing.assert_array_equal(rr.Points3D.call_args.args[0],[visible])
        self.assertEqual(render_birds(rr,frame,np.eye(4),{1:outside}),[])
        rr.Clear.assert_called_once_with(recursive=False)

    def test_camera_subtree_is_excluded_from_the_3d_view(self):
        world, camera = demo_blueprint(1280,720).root_container.contents
        self.assertEqual(world.contents,["$origin/**","- /world/camera/color/**"])
        self.assertEqual(camera.origin,"world/camera/color")

    def test_camera_boxes_keep_the_original_styles_except_for_color(self):
        demo = SimpleNamespace(rr=Mock(),camera_size=(32,32),tr=SimpleNamespace(props={}),
            policy=SimpleNamespace(origin=np.zeros(2),forward=np.array([1.,0.]),phase="CENTERING"))
        frame = SimpleNamespace(width=32,height=32,sim_time_s=1.,fov_y_rad=1.,data=bytes(32*32*4))
        with patch("bird_nest_avoidance.wheel_geometry"),patch("bird_nest_avoidance.ground_plane",return_value=np.zeros(3)):
            Demo.camera(demo,frame,[],{"camera_front_link":np.eye(4)},(2,3,10,12),True,[(13,4,20,8)])
        nest,bird = [call.kwargs for call in demo.rr.Boxes2D.call_args_list]
        self.assertEqual(nest,dict(mins=[[2,3]],sizes=[[9,10]],colors=[BOX_PINK],
                                  labels=["BIRD NEST"],show_labels=True))
        self.assertEqual(bird,dict(mins=[[13,4]],sizes=[[8,5]],colors=[BOX_PINK],
                                  labels=["BIRD"],show_labels=True,radii=2.))

    def test_headland_reverses_heading_after_the_whole_rig_clears_the_field(self):
        origin = np.array([60.,60.])
        with patch.dict(os.environ,{"GEARBOX_FIELD_LAYOUT":str(Path(__file__).resolve().parents[1]/"crates/gearbox-fields/src/layouts/mixed.json")}):
            edge = field_end_east(origin)
        route = HeadlandRoute(origin,np.array([1.,0.]),edge,4.2)
        self.assertEqual(edge,152.5)
        self.assertGreater(route.entry[0]-route.rear_tool_reach,edge)
        rear = route.entry-np.array([.29,0.])
        yaw,yaw_rate,now = .02,0.,0.
        farthest_east = rear[0]
        phases = []
        controller = HeadlandTurn(route,now)
        timings = (.47,.98,.30,.87,.26,.31,.53,.64,.38,.46,.78,.57,.82,.44,.92,.32)
        for dt in timings*7:
            phase,speed,rate = controller.update(now,rear,yaw,rear[0]-136.5)
            if not phases or phase != phases[-1]:
                phases.append(phase)
            if phase == "NEXT_ROW":
                break
            step = dt/20
            for _ in range(20):
                yaw_rate += (rate-yaw_rate)*step/.33
                yaw += yaw_rate*step
                rear += speed*step*np.array([np.cos(yaw),np.sin(yaw)])
            now += dt
            farthest_east = max(farthest_east,rear[0])
        self.assertEqual(phases,["U_TURN","ALIGN_NEXT_ROW","NEXT_ROW"])
        self.assertLessEqual(abs(yaw+np.pi),.085)
        self.assertGreater(farthest_east,route.entry[0]+7.)
        self.assertLessEqual(abs(route.row_error(rear)),.15)
        nest = route.nest_position(2.3)
        self.assertAlmostEqual(nest[0],edge-NEST_DEPTH_M)
        self.assertAlmostEqual((nest-route.exit)@route.right,2.3)

    def test_alignment_is_one_way_and_brakes_before_the_nest_if_it_cannot_settle(self):
        route = HeadlandRoute(np.array([60.,60.]),np.array([1.,0.]),152.5,4.2)
        controller = HeadlandTurn(route,130.96)
        overshot = route.exit-.55*route.forward+.60*route.right
        self.assertEqual(controller.update(154.16,overshot,3.04,21.)[0],"ALIGN_NEXT_ROW")
        with patch.object(route,"progress",side_effect=AssertionError("must not reacquire the arc")):
            self.assertEqual(controller.update(155.54,overshot,2.72,20.)[0],"ALIGN_NEXT_ROW")
            with self.assertRaisesRegex(RuntimeError,"could not align"):
                controller.update(166.,overshot,2.72,6.9)

    def test_simulator_start_failure_exposes_native_error(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            log = root/"gearbox/logs/demo.log"
            log.parent.mkdir(parents=True)
            output = root/"output"
            output.mkdir()
            def failed_launch(*args,**kwargs):
                log.write_text("Error: WaylandError(Connection(NoCompositor))\n")
                return SimpleNamespace(returncode=1,stderr="simulator exited",stdout="")
            with patch.dict(os.environ,{"XDG_STATE_HOME":directory}),patch.object(record_birds.subprocess,"run",side_effect=failed_launch):
                with self.assertRaisesRegex(RuntimeError,"NoCompositor"):
                    record_birds.start_simulator(root/"gearbox", "demo", output)
            self.assertIn("simulator exited",(output/"startup-error.log").read_text())
            self.assertIn("NoCompositor",(output/"startup-error.log").read_text())
            self.assertFalse((output/"launch.json").exists())

    def test_rgb_only_stream_does_not_allocate_unused_depth_buffer(self):
        stream = SensorStream(Mock(),"peer","topic","camera",frozenset({0}))
        depth = _CAM_HEADER.pack(1.,1.,80.,0,128,16,0,1,1,0,9,0,512,0,0)+bytes(512)
        self.assertIsNone(stream._push_camera_wire(depth))
        self.assertEqual(stream._cam_bufs,{})

    def test_control_uses_tf_received_after_blocking_bird_requests(self):
        demo,flock = Mock(),Mock()
        events = []
        def update(now, **_):
            events.append("birds")
            return {i:np.zeros(3) for i in range(len(BIRD_IDS))}
        def poll():
            events.append("tf")
            demo.tr.tf.sim_time_s = 2.4
            demo.tr.frames = {"chassis":np.eye(4)}
            demo.tr.frames["chassis"][:3,3] = [12.,60.,1.]
            demo.tr.wall = 10.
        flock.update.side_effect = update
        demo.tr.poll.side_effect = poll
        with patch("bird_field_demo.time.monotonic",return_value=10.1):
            now,xyz,_,birds = bird_control_sample(demo,flock,1.2)
        self.assertEqual(events,["birds","tf"])
        self.assertEqual(now,2.4)
        np.testing.assert_allclose(xyz,[12.,60.,1.])
        self.assertEqual(len(birds),len(BIRD_IDS))

    def test_stalled_tf_is_rejected_after_bird_requests(self):
        demo,flock = Mock(),Mock()
        demo.tr.wall = 10.
        flock.update.return_value = {i:np.zeros(3) for i in range(len(BIRD_IDS))}
        with patch("bird_field_demo.time.monotonic",return_value=11.1):
            self.assertIsNone(bird_control_sample(demo,flock,1.))
        with patch("bird_field_demo.time.monotonic",return_value=13.1):
            with self.assertRaisesRegex(RuntimeError,"TF stream stalled"):
                bird_control_sample(demo,flock,1.)

    def test_missing_native_pose_is_not_replaced_by_cached_pose(self):
        flock = SimpleNamespace(events=Mock(),gb=Mock(),loaded={"field_bird_0"},poses={0:np.zeros(3)})
        flock.events.poll.return_value = []
        flock.gb.list.return_value = []
        self.assertEqual(BirdFlock.read_poses(flock),{})

    def test_bird_pose_requests_use_independent_clients_in_bounded_batches(self):
        ready = threading.Barrier(BIRD_REQUEST_WORKERS,timeout=2.)
        self.assertLess(BIRD_REQUEST_WORKERS,16)
        def load(*args,**kwargs):
            if int(args[0].rsplit("_",1)[1]) < BIRD_REQUEST_WORKERS:
                ready.wait()
            return SimpleNamespace(ok=True)
        clients = [Mock() for _ in range(BIRD_REQUEST_WORKERS)]
        for client in clients:
            client.load_enu.side_effect = load
        demo = SimpleNamespace(gb=Mock(),tr=SimpleNamespace(frames={"chassis":np.eye(4)},props={}),
                               policy=SimpleNamespace(forward=np.eye(2)[0],left=np.eye(2)[1]))
        with patch("bird_obstacles.Gearbox",side_effect=clients),patch("bird_obstacles.wheel_geometry"), \
             patch("bird_obstacles.ground_plane",return_value=np.zeros(3)):
            flock = BirdFlock(demo)
        self.assertEqual(len(flock.clients),BIRD_REQUEST_WORKERS)
        flock.desired = lambda i,t:(np.array([12.,i+t,1.]),0.)
        flock.read_poses = Mock(return_value={})
        self.assertEqual(flock.update(10.),{})
        requests = {c.args[0]:c for client in clients for c in client.load_enu.call_args_list}
        self.assertEqual(set(requests),set(BIRD_IDS))
        for index,bird_id in enumerate(BIRD_IDS):
            req = requests[bird_id]
            self.assertEqual(req.args[1],str(Path(__file__).resolve().parents[1]/"bin/gearbox/assets/animals/lapwing"/BIRD_ASSETS[index]))
            self.assertEqual(req.kwargs["variants"],[("/bird","motion",BIRD_VARIANTS[index])])
            keys = json.loads(req.kwargs["extra"]["motion_path"])
            self.assertEqual(len(keys),41)
            self.assertEqual(keys[0],[10.,float(index),1.,12.,-90.])
            self.assertEqual(keys[-1][0],15.)
        flock.read_poses.assert_called_once_with(calibrate=False)
        flock.update(10.5)
        self.assertFalse(flock.path_uploaded)
        self.assertEqual(sum(client.load_enu.call_count for client in clients),len(BIRD_IDS))

    def test_existing_recording_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            (Path(directory)/"report.json").write_text("{}")
            with self.assertRaisesRegex(RuntimeError,"not empty"):
                record_birds.main(["--output",directory])

    def test_duplicate_controller_is_rejected_before_launch(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            locks=root/"target/bird-nest/locks"
            locks.mkdir(parents=True)
            with (locks/"bird-nest-demo.lock").open("a") as lock:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                with patch.object(record_birds,"ROOT",root),patch.object(record_birds,"launch") as launch:
                    with self.assertRaisesRegex(RuntimeError,"already owns"):
                        record_birds.main([])
                    launch.assert_not_called()

    def test_monitor_aborts_when_viewer_disappears(self):
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)
            (output/"ready.json").write_text("{}")
            process=Mock()
            process.poll.return_value=None
            with patch.object(record_birds,"port_open",return_value=False):
                with self.assertRaisesRegex(RuntimeError,"Rerun disconnected"):
                    record_birds.monitor(process,io.StringIO(),os.getpid(),record_birds.parser().parse_args([]),output)

    def test_monitor_aborts_when_simulator_disappears(self):
        process=Mock()
        process.poll.return_value=None
        with self.assertRaisesRegex(RuntimeError,"Gearbox closed"):
            record_birds.monitor(process,io.StringIO(),-1,record_birds.parser().parse_args([]),Path("/tmp"))

    def test_monitor_propagates_controller_failures(self):
        process=Mock(returncode=1)
        process.poll.return_value=1
        with self.assertRaisesRegex(RuntimeError,"controller exited 1"):
            record_birds.monitor(process,io.StringIO(),os.getpid(),record_birds.parser().parse_args([]),Path("/tmp"))

    def test_transport_blocked_controller_is_reaped(self):
        process=Mock(pid=123456)
        process.poll.return_value=None
        process.wait.side_effect=[subprocess.TimeoutExpired("controller",8),0]
        with patch.object(record_birds.os,"killpg") as kill:
            record_birds.stop_controller(process)
            self.assertEqual([call.args for call in kill.call_args_list],
                [(123456,signal.SIGINT),(123456,signal.SIGKILL)])


if __name__=="__main__":
    unittest.main()
