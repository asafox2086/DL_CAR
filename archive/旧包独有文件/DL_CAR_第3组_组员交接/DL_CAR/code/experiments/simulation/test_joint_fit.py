from pathlib import Path
import copy,json,unittest
import joint_fit as f
trace=json.loads((Path(__file__).parent/'inputs/trace.json').read_bytes())


def synthetic():
    data=f.template(trace)
    data['measured_by']='synthetic regression only'
    for key,tick in zip(f.NAMES,trace['samples'][0]['ticks']):
        data['axes'][key].update(samples=[[tick-25,-2.0],[tick+25,2.0]],holdout=[[tick,0.0]])
    return data


class Tests(unittest.TestCase):
    def setUp(self):
        self.d=synthetic()
        self.g=self.d['axes']['15']
    def test_projection(self):
        result=f.project(trace,self.d)
        self.assertEqual(len(result['frames']),10)
        self.assertEqual(result['axes']['15']['holdout_max_abs'],0)
    def test_negative_counts(self):
        self.g.update(samples=[[-244,3],[-171,-2]],holdout=[[-211,1]])
        model=f.ET.parse(f.URDF).find(".//joint[@name='omx_gripper']")
        fn,metrics=f.fit_axis(self.g,model,'mm')
        self.assertAlmostEqual(fn(-244),.003)
        self.assertAlmostEqual(fn(-171),-.002)
        with self.assertRaises(ValueError):fn(4050)
    def test_shift(self):
        self.g['samples'][0][0]=-211
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_duplicate(self):
        self.g['samples'].append(self.g['samples'][0])
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_extrapolation(self):
        self.g.update(samples=[[0,0],[20,1]],holdout=[[10,.5]])
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_identity(self):
        self.d['mac']='wrong'
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_unit(self):
        self.g['unit']='deg'
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_unknown_reference(self):
        self.d['reference_session']='unknown'
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_holdout(self):
        self.g['holdout']=[]
        with self.assertRaises(ValueError):f.project(trace,self.d)
    def test_template(self):
        with self.assertRaises(ValueError):f.project(trace,f.template(trace))


if __name__=='__main__':unittest.main(verbosity=2)
