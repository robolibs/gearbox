import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1] / "scripts/control"))
from bird_obstacles import CRUISE_SPEED, MAX_SPEED, BirdMpc, YieldGate, footprint_clearance
from bird_routes import BIRD_IDS, BIRD_VARIANTS, FLYING_BIRDS, STOP_HOLD_S, YIELD_BIRD, FlockRoutes, bird_motion


class BirdTests(unittest.TestCase):
    def test_ground_bird_lingers_and_low_flyer_can_cross(self):
        self.assertTrue(all(abs(bird_motion(YIELD_BIRD,t)[0][1]) < 3. for t in np.arange(0.,40.,.1)))
        self.assertLess(bird_motion(2,0)[0][1],0)
        self.assertGreater(bird_motion(2,20)[0][1],0)
        join = 20./.85
        left,left_yaw = bird_motion(2,join-.001)
        right,right_yaw = bird_motion(2,join+.001)
        self.assertLess(np.linalg.norm(right-left),.003)
        self.assertAlmostEqual(left_yaw,right_yaw,delta=.001)
        self.assertGreater(np.linalg.norm(bird_motion(2,39)[0]-bird_motion(2,40)[0]),.5)

    def test_airborne_birds_keep_travelling_turning_and_changing_height(self):
        self.assertEqual(len(BIRD_IDS),24)
        self.assertEqual(len(FLYING_BIRDS),7)
        for index in FLYING_BIRDS:
            samples = [bird_motion(index,t) for t in np.arange(0.,160.,.1)]
            points = np.asarray([point for point,_ in samples])
            velocity = np.diff(points,axis=0)[:,:2]/.1
            self.assertGreater(np.linalg.norm(velocity,axis=1).min(),.6)
            self.assertGreater(np.ptp(points[:,2]),2.)
            heading = np.asarray([[math.cos(yaw),math.sin(yaw)] for _,yaw in samples[:-1]])
            self.assertGreater(np.sum(heading*velocity,axis=1).min(),.6)
        for index in (3,4,5,6):
            self.assertTrue(all(abs(bird_motion(index,t)[0][1]) > 6.5 for t in np.arange(0.,160.,.1)))

    def test_extra_ground_birds_walk_or_peck_off_the_line(self):
        self.assertEqual(BIRD_VARIANTS.count("walk"),10)
        self.assertEqual(BIRD_VARIANTS.count("peck"),7)
        for index in range(7,len(BIRD_IDS)):
            if index in FLYING_BIRDS:
                continue
            points = np.asarray([bird_motion(index,t)[0] for t in np.arange(0.,100.,.2)])
            self.assertGreater(np.abs(points[:,1]).min(),5.)
            np.testing.assert_allclose(points[:,2],0.)
            if BIRD_VARIANTS[index] == "walk":
                self.assertGreater(np.ptp(points[:,0]),5.)
            else:
                self.assertEqual(np.ptp(points[:,0]),0.)

    def test_harrow_not_just_tractor_is_protected(self):
        bounds = (-7.,2.8,3.2)
        self.assertLess(footprint_clearance([0,0],0,bounds,[-6,3.3]),0)
        self.assertAlmostEqual(footprint_clearance([0,0],0,bounds,[-6,4.2]),.6)
        self.assertLess(footprint_clearance([10,10],math.pi/2,bounds,[6.7,4]),0)

    def test_mpc_binding_tracks_obstacle_velocity_and_plans(self):
        mpc = BirdMpc([0,0],0,(-6.8,2.8,3.2))
        for i in range(15):
            now = i*.1
            cmd = mpc.tick(now,[0,0],0,0.,0.,{0:np.array([12.,7.-now*.6,0])})
            self.assertTrue(cmd.valid)
            self.assertGreaterEqual(cmd.linear_velocity,0)
            self.assertLessEqual(cmd.linear_velocity,MAX_SPEED)
        self.assertLess(mpc.obstacles.velocity(0)[1],-.4)
        self.assertFalse(mpc.gate.waiting)

    def test_long_interval_brakes_then_recovers_on_original_path(self):
        mpc = BirdMpc([60,60],0,(-6.8,2.8,3.2))
        mpc.tick(0.,[70,60],0,1.,0.,{})
        command = mpc.tick(3.208,[71,60],0,1.,0.,{0:np.array([80.,50.,0.])})
        self.assertEqual(command.linear_velocity,0.)
        self.assertTrue(mpc.recovering)
        self.assertEqual(mpc.interval_resets,1)
        for now in (3.4,3.6,3.8):
            command = mpc.tick(now,[71,60],0,.1,0.,{0:np.array([80.,50.-now,0.])})
            self.assertEqual(command.linear_velocity,0.)
        self.assertTrue(mpc.recovering)
        command = mpc.tick(4.,[71,60],0,0.,0.,{})
        self.assertFalse(mpc.recovering)
        self.assertEqual(command.linear_velocity,0.)
        for now in (4.4,4.8,5.2):
            command = mpc.tick(now,[71,60],0,0.,0.,{})
        self.assertGreater(command.linear_velocity,0.)
        self.assertAlmostEqual(command.angular_velocity,0.,delta=.01)
        np.testing.assert_allclose(mpc.origin,[60,60])
        self.assertTrue(mpc.tracker.predicted_trajectory())

    def test_repeated_lost_samples_never_move(self):
        mpc = BirdMpc([0,0],0,(-7.,2.8,3.2))
        mpc.tick(0.,[0,0],0,0.,0.,{})
        for now in (3.208,6.5,9.8,13.):
            command = mpc.tick(now,[0,0],0,0.,0.,{})
            self.assertEqual(command.linear_velocity,0.)
            self.assertTrue(mpc.recovering)
        self.assertEqual(mpc.interval_resets,4)

    def test_fresh_observations_at_reported_slow_cadence_do_not_deadlock(self):
        mpc = BirdMpc([0,0],0,(-7.,2.8,3.5))
        now = 0.
        mpc.tick(now,[0,0],0,0.,0.,{})
        for delay in (1.24,1.78,1.19,1.33,1.15)*15:
            now += delay
            command = mpc.tick(now,[0,0],0,0.,0.,{0:np.array([12.,9.,0.])})
            self.assertGreater(command.linear_velocity,0.)
            self.assertFalse(mpc.gate.waiting)
        self.assertEqual(mpc.interval_resets,0)

    def test_invalid_timestamps_do_not_mutate_trackers(self):
        mpc = BirdMpc([0,0],0,(-7.,2.8,3.2))
        mpc.tick(1.,[0,0],0,0.,0.,{})
        for now in (1.,0.,float("nan"),float("inf")):
            with self.assertRaisesRegex(RuntimeError,"invalid MPC timestamp"):
                mpc.tick(now,[0,0],0,0.,0.,{0:np.array([8.,0.,0.])})
            self.assertEqual(mpc.previous,1.)
            self.assertEqual(len(mpc.obstacles),0)

    def test_resync_does_not_release_an_occupied_corridor(self):
        mpc = BirdMpc([0,0],0,(-7.,2.8,3.2))
        mpc.tick(0.,[0,0],0,0.,0.,{})
        for now in (3.208,3.4,3.6,3.8,4.5,5.2,5.9):
            command = mpc.tick(now,[0,0],0,0.,0.,{0:np.array([5.,0.,0.])})
            self.assertEqual(command.linear_velocity,0.)
        self.assertFalse(mpc.recovering)
        self.assertTrue(mpc.gate.waiting)

    def test_finished_requires_original_line_and_heading(self):
        mpc = BirdMpc([60,60],0,(-7,2.8,3.2))
        self.assertTrue(mpc.returned([113,60],0))
        self.assertFalse(mpc.returned([113,60.4],0))
        self.assertFalse(mpc.returned([113,60],.2))

    def test_closed_loop_crossing_and_pecking_birds(self):
        self.closed_loop()

    def test_closed_loop_recovers_from_rendering_gaps(self):
        self.closed_loop({20,60,120})

    def closed_loop(self, gaps=()):
        bounds = (-6.8,2.8,3.2)
        mpc = BirdMpc([0,0],0,bounds)
        routes = FlockRoutes()
        xy,yaw,speed,turn = np.zeros(2),0.,0.,0.
        minimum,deviation,wait_s = math.inf,0.,0.
        now = 0.
        for tick in range(1500):
            dt = 3.208 if tick in gaps else .15
            now += dt
            routes.react(now,xy,max(speed,CRUISE_SPEED),bounds,
                stationary_yield=mpc.gate.waiting and not mpc.recovering and speed<.05)
            birds = {i:routes.at(i,now)[0] for i in range(len(BIRD_IDS))}
            minimum = min(minimum,*(footprint_clearance(xy,yaw,bounds,p) for p in birds.values()))
            self.assertGreater(minimum,.25)
            command = mpc.tick(now,xy,yaw,speed,turn,birds)
            speed += float(np.clip(command.linear_velocity-speed,-dt,dt))
            turn = command.angular_velocity
            yaw += turn*dt
            xy += speed*np.array([math.cos(yaw),math.sin(yaw)])*dt
            deviation = max(deviation,abs(xy[1]))
            if mpc.gate.waiting and speed < .05:
                wait_s += dt
            if mpc.returned(xy,yaw):
                break
        self.assertTrue(mpc.returned(xy,yaw),(xy,yaw,speed))
        self.assertLess(deviation,.20)
        self.assertEqual(set(routes.escapes),{0,2})
        self.assertEqual(mpc.interval_resets,len(gaps))
        if not gaps:
            self.assertGreaterEqual(wait_s,STOP_HOLD_S)
            self.assertLess(wait_s,4.)
            self.assertLess(now,36.)

    def test_lingering_bird_requires_a_real_sustained_stop_before_escape(self):
        routes = FlockRoutes()
        cart,bounds = np.array([5.,0.]),(-6,2.8,3.5)
        for now,stopped in ((4.,True),(4.7,False),(5.,True),(5.6,True)):
            routes.react(now,cart,CRUISE_SPEED,bounds,stationary_yield=stopped)
            self.assertNotIn(YIELD_BIRD,routes.escapes)
        routes.react(5.9,cart,CRUISE_SPEED,bounds,stationary_yield=True)
        self.assertIn(YIELD_BIRD,routes.escapes)
        np.testing.assert_allclose(routes.at(YIELD_BIRD,5.9)[0],bird_motion(YIELD_BIRD,5.9)[0])
        self.assertTrue(all(routes.at(YIELD_BIRD,t)[0][1] >= 7.99 for t in np.arange(8.,40.,.1)))

    def test_waits_for_clear_corridor_instead_of_detouring(self):
        gate = YieldGate((-7.,2.8,3.2))
        self.assertFalse(gate.update(0,0,[(12,4,0,-.7)]))
        self.assertTrue(gate.update(5,6.5,[(12,1,0,-.7)]))
        self.assertTrue(gate.update(10,6.5,[(12,-7,0,-.7)]))
        self.assertTrue(gate.update(10.5,6.5,[(12,-7,0,-.7)]))
        self.assertFalse(gate.update(11.1,6.5,[(12,-7,0,-.7)]))
        self.assertTrue(gate.update(12,0,[(5,0,0,0)]))

    def test_wait_distance_tracks_braking_distance_not_six_second_cruise(self):
        gate = YieldGate((-7.,2.8,3.2))
        self.assertFalse(gate.update(0,0,[(12,0,0,0)],speed=1.1))
        self.assertFalse(gate.update(1,5,[(12,0,0,0)],speed=1.1))
        self.assertTrue(gate.update(2,6.5,[(12,0,0,0)],speed=1.1))
        self.assertTrue(gate.update(3,6.5,[(12,0,0,0)],speed=0.))
        self.assertTrue(YieldGate(gate.bounds).update(0,0,[(8,0,0,0)],speed=2.))


if __name__ == "__main__":
    unittest.main()
