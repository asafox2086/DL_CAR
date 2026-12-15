from copy import deepcopy
import unittest
from robot.wrist_capture import limit,extract

START=[2303,2203,1993,1665,5213]

def trace():
    rows=[]
    for k,w in enumerate([1665]*8+list(range(1666,1890,8))+[1890]*8):
        rows.append(dict(ticks=START[:3]+[w,5213],errors=[0]*5,enabled=[1]*5,
                         voltage=[12.2]*5,t=.08*k))
    return rows

class TestRecorder(unittest.TestCase):
    def test_actual(self):
        rows=trace()
        poses=extract(rows,START)
        self.assertEqual(poses[-1],rows[-1]['ticks'])
        self.assertTrue(all(p in [r['ticks'] for r in rows] for p in poses))
        self.assertTrue(all(6<=b[3]-a[3]<=64 for a,b in zip([START]+poses,poses)))

    def test_partial(self):
        rows=trace()[:9]
        for k in range(8):
            rows.append(dict(rows[-1],t=rows[-1]['t']+.1,ticks=START[:3]+[1676,5213]))
        self.assertEqual(len(extract(rows,START)),1)

    def test_reject(self):
        for key,idx,value in [('ticks',0,2340),('ticks',4,5290),('voltage',2,10.8),
                              ('errors',3,1),('enabled',3,0),('ticks',3,1691),('ticks',3,2100)]:
            with self.subTest(field=key,axis=idx):
                rows=deepcopy(trace())
                rows[14][key][idx]=value
                with self.assertRaises((RuntimeError,ValueError)):
                    extract(rows,START)
        for rows in ([],trace()[:11],trace()[:25],trace()[:10]+trace()[20:]):
            with self.assertRaises(ValueError): extract(rows,START)

    def test_only_wrist(self):
        for axis in (11,12,13,15):
            self.assertIsNone(limit(axis,1700,1736)[0])
        self.assertIsNone(limit(14,1700,1664)[0])
        self.assertIsNone(limit(14,2089,2125)[0])
        self.assertEqual(limit(14,2080,2116)[0],2089)
        self.assertEqual(limit(14,1700,1736)[0],1724)

if __name__=='__main__': unittest.main()
