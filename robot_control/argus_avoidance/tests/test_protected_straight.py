import unittest
from dataclasses import replace
from argus_avoidance.v33.stop_study import trial
from argus_avoidance.v33.protected_straight import Feedback, ProtectedStraight


class StopStudy(unittest.TestCase):
    def test_stop_after_coast(self):
        phase,reason,mm,confirmed = trial(0,.6)
        self.assertEqual((phase,reason),('settled','time_limit'))
        self.assertTrue(0 < mm < 40)
        self.assertGreater(confirmed, .95)

    def test_queued_stop(self):
        for lag in (10,20):
            for decel in (.6,.35):
                phase,reason,mm,confirmed = trial(lag,decel)
                self.assertEqual((phase,reason),('fault','excess_stop_distance'))
                self.assertGreater(mm,40)
                self.assertIsNone(confirmed)

    def test_obstacle(self):
        self.assertEqual(trial(0,.6,obstacle=True)[:2],('settled','body_or_margin_conflict'))

    def test_stall(self):
        self.assertEqual(trial(0,.6,speed=0.)[0],'inconclusive')

    def test_interlocks(self):
        for key in ('link_ok','guard_ok','cutoff_ok','supervised'):
            def lost(i,f):
                return replace(f,**{key:False}) if i==21 else f
            self.assertEqual(trial(0,.6,event=lost)[0],'fault')

    def test_stop_evidence_required(self):
        for field,value in [('pending',1),('stop_ack',False)]:
            def stale(i,f):
                return replace(f,**{field:value}) if i>=40 else f
            self.assertEqual(trial(0,.6,event=stale)[1],'stop_timeout')

    def test_stale_and_repeated_feedback(self):
        for stamp in (.1,.40,float('nan')):
            def stale(i,f):
                return replace(f,stamp=stamp) if i==21 else f
            self.assertEqual(trial(0,.6,event=stale)[0],'fault')

    def test_motion_after_stop(self):
        def replay(i,f):
            return replace(f,left_speed=.02,right_speed=.02) if i==85 else f
        self.assertEqual(trial(0,.6,event=replay)[1],'motion_after_stop')

    def test_drift_or_stuck_wheel(self):
        for change in [dict(yaw=.04),dict(left_speed=0.),dict(left_speed=-.03)]:
            self.assertEqual(trial(0,.6,event=lambda i,f: replace(f,**change)
                                   if i==30 else f)[1],'motion_limit')

    def test_start_blocks_pending_and_restart(self):
        run=ProtectedStraight()
        f=Feedback(0.,0.,0.,0.,0.,1,True,True,True,True,True)
        self.assertEqual(run.start(0.,f),(0,0))
        self.assertEqual(run.phase,'fault')
        self.assertEqual(run.start(0.,replace(f,pending=0)),(0,0))
        self.assertEqual(run.phase,'fault')
        run.close()

    def test_cached_ack(self):
        self.assertEqual(trial(0,.6,event=lambda i,f: replace(f,ack_id=0))[1],'stop_timeout')

    def test_frozen_path(self):
        result = trial(0,.6,event=lambda i,f: replace(f,path=min(.002,f.path)))
        self.assertEqual(result[1],'odometry_disagreement')
        self.assertIsNone(result[3])

    def test_no_false_proof(self):
        self.assertIsNone(trial(0,.6,speed=0.)[3])
        self.assertIsNone(trial(0,.6,event=lambda i,f: replace(f,pending=1) if i>85 else f)[3])

    def test_known_bad_envelope_refused(self):
        self.assertEqual(trial(10,.6,predicted_lag=.2)[1],'braking_budget')
        self.assertEqual(trial(0,.6,predicted_braking=.1)[1],'braking_budget')
        self.assertEqual(trial(0,.6,predicted_lag=float('nan'))[1],'braking_budget')

    def test_no_envelope(self):
        r=ProtectedStraight()
        r.start(0.,Feedback(0.,0.,0.,0.,0.,0,True,True,True,True,True))
        self.assertEqual(r.reason,'braking_budget')
        r.close()
