"""No hardware. Exercise the real observation loop against a synthetic ROS clock."""
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch, call
from test_bottle_teach import load, TARGET


class PickVision(unittest.TestCase):
    def setUp(self):
        import pathlib
        ac=Mock(ROOT=pathlib.Path('.'))
        self.ros=Mock()
        self.p=load('bottle_pick',{'arm_control':ac,'rclpy':self.ros,'fcntl':Mock(),
                    'rclpy.signals':Mock(),'tf2_ros':Mock(),'bottle_localize':Mock()})
        self.t=10.
        self.station=Mock()
        self.node=self.station.node
        self.node.get_clock().now.side_effect=lambda:NS(nanoseconds=int(self.t*1e9))
        self.node.count_publishers.return_value=1
        self.p.time=NS(monotonic=lambda:self.t)
        self.ros.spin_once.side_effect=self.tick
        self.trigger=Mock()
        self.frames=[]
        self.mode='silent'
        self.p.BottleObserver.side_effect=self.observer
        modules=patch.dict(sys.modules,{'rgbd_check':NS(timestamp=lambda x:x,TOPICS={'rgb':(object,'rgb')},
                         qos_profile_sensor_data=1),'rgbd_enable':NS(trigger=self.trigger)})
        modules.start()
        self.addCleanup(modules.stop)

    def observer(self,*args,**kw):
        obs=NS(subscriptions=[],depths=[],atlas_frames=[],problem='',confirmed=Mock(return_value=None))
        self.frames.append(obs)
        if self.mode=='ok' or self.mode=='recover' and len(self.frames)==2:
            obs.confirmed.return_value=TARGET
        return obs

    def tick(self,node,timeout_sec):
        self.t+=timeout_sec
        now=int(self.t*1e9)
        obs=self.frames[-1]
        if self.mode in ('atlas','bottle','rgb'):
            node.create_subscription.call_args.args[2](now)
        if self.mode in ('atlas','bottle','depth'):
            obs.depths.append(now)
        if self.mode=='bottle':
            obs.atlas_frames.append(now)
            obs.problem='需要一个清楚的瓶子'

    def test_one_recovery_fresh_history(self):
        self.mode='recover'
        self.assertEqual(self.p.prepare_target(self.station),TARGET)
        self.assertEqual(self.trigger.call_args_list,[call(self.node,'stop_camera'),call(self.node,'start_camera')])
        self.assertEqual(self.node.destroy_subscription.call_count,2)
        self.assertGreater(self.frames[1].confirmed.call_args.args[0],self.frames[0].confirmed.call_args.args[0])
        self.p.motion=Mock()
        self.p.observe=Mock(side_effect=RuntimeError('失效'))
        with self.assertRaisesRegex(RuntimeError,'失效'):
            self.p.prepare_target(self.station)
        self.p.motion.assert_not_called()

    def test_persistent_loss_bounded(self):
        with self.assertRaisesRegex(RuntimeError,'USB'):
            self.p.prepare_target(self.station)
        self.assertEqual(self.trigger.call_count,2)
        self.assertLess(self.t,32)

    def test_no_restart_when_only_one_stream_missing_or_inference_fails(self):
        for mode,reason in [('atlas','推理'),('rgb','缺少实时深度'),('depth','缺少实时彩色'),('bottle','清楚的瓶子')]:
            self.mode=mode
            with self.subTest(mode=mode),self.assertRaisesRegex(RuntimeError,reason):
                self.p.prepare_target(self.station)
        self.mode='atlas'
        self.node.count_publishers.return_value=0
        with self.assertRaisesRegex(RuntimeError,'AtlasStart'):
            self.p.prepare_target(self.station)
        self.trigger.assert_not_called()

    def test_camera_service_failure(self):
        self.trigger.side_effect=RuntimeError('timeout')
        with self.assertRaisesRegex(RuntimeError,'恢复失败'):
            self.p.prepare_target(self.station)
        self.assertEqual(self.trigger.call_count,1)

    def test_regular_observation_and_station_errors_do_not_restart(self):
        with self.assertRaisesRegex(RuntimeError,'USB'):
            self.p.observe(self.station,timeout=5.)
        self.station.verify.side_effect=RuntimeError('station')
        with self.assertRaisesRegex(RuntimeError,'station'):
            self.p.prepare_target(self.station)
        self.trigger.assert_not_called()

    def test_healthy(self):
        self.mode='ok'
        self.assertEqual(self.p.prepare_target(self.station),TARGET)
        self.trigger.assert_not_called()
        self.assertFalse(self.p.same_target(dict(TARGET,x=TARGET['x']+.019),TARGET))


if __name__=='__main__':
    unittest.main()
