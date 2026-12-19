import math, unittest
from sim import Case, Controller, Field, optical, simulate, rad

class TestPostTrace(unittest.TestCase):
    def test_optics(self):
        self.assertAlmostEqual(optical(0),1)
        self.assertGreater(optical(8),optical(13))
        self.assertAlmostEqual(optical(30),optical(-30))
    def test_peak_centroid_and_sign(self):
        def pulse(center):
            return [(i*.01,i*.4,math.exp(-.5*((i*.4-center)/8)**2)) for i in range(101)]
        a=Controller.peak(pulse(19));b=Controller.peak(pulse(21))
        self.assertAlmostEqual(b[0]-a[0],2.,delta=.08)
        self.assertGreater(math.atan((b[0]-a[0])/24),0)
    def test_mirror_and_counts(self):
        c=Case(noise=0,gyro_noise=0)
        results=[simulate(r,c,entry_bias=5) for r in 'LR']
        for z in results:
            self.assertTrue(z['success'],z['reason'])
            self.assertEqual((z['nx'],z['ny']),(4,3))
            self.assertTrue(z['music'])
            accepted=[(e['axis'],e['index']) for e in z['events'] if e['kind']=='cross' and e['accepted']]
            self.assertEqual(accepted,[('x',i) for i in range(1,5)]+[('y',i) for i in range(1,4)])
            self.assertGreater(z['retries'],0)
            self.assertGreater(z['goal_margin_mm'],0)
            self.assertFalse(z['outline_outside'])
        self.assertAlmostEqual(results[0]['goal_margin_mm'],results[1]['goal_margin_mm'],delta=1)
    def test_fail_does_not_play(self):
        bad=simulate('L',Case(start_lateral=-90,start_heading=15,noise=0,gyro_noise=0),entry_bias=5)
        self.assertFalse(bad['success'])
        self.assertFalse(bad['music'])
    def test_course_mirror(self):
        l,r=Field('L'),Field('R')
        self.assertAlmostEqual(l.goal[0],-r.goal[0])
        self.assertAlmostEqual(l.goal[1],r.goal[1])
        self.assertEqual(l.ys,r.ys)

if __name__=='__main__':unittest.main()
