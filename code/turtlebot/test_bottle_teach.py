"""Exercise BottleGuide with a temporary draft, fake bus and no ROS or serial I/O."""
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


ROBOT=Path(__file__).resolve().parent/'robot'
IDS=range(11,16)
BOUNDS={i:(8,4087) for i in IDS}
TARGET=dict(x=.29,y=.0,z=.12,frame='base_link',point_type='bottle_surface')


def load(name,stubs):
    spec=importlib.util.spec_from_file_location(name,ROBOT/(name+'.py'))
    mod=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,stubs):
        spec.loader.exec_module(mod)
    return mod


class Bus:
    def __init__(self):
        self.pos={i:2000 for i in IDS}
        self.drive_modes={i:0 for i in IDS}
        self.writes=[]
        self.voltage=12.
        self.gripping=False

    def sample(self,require_torque=False):
        state={i:dict(pos=p,goal=p,torque=1,current_ticks=0,voltage=self.voltage)
               for i,p in self.pos.items()}
        if self.gripping:
            state[15].update(goal=2200,current_ticks=20)
        return state

    def read(self,i,addr,size):
        return {102:65,108:3,112:3,64:1,70:0,132:self.pos[i]}[addr]

    def write(self,i,addr,size,value):
        self.writes.append((i,addr,value))
        if addr==116:
            if i==15 and value==2200:
                self.pos[i]=2100
                self.gripping=True
            else:
                if i==15:
                    self.gripping=False
                self.pos[i]=value


class BottleTeach(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        ac=SimpleNamespace(ROOT=Path(temp.name),IDS=IDS,emit=Mock(),Arm=None,Station=None,
                           hold=Mock(),identity=None,load_config=None,move=Mock(),port=None)
        self.p=load('bottle_pick',{'arm_control':ac,'rclpy':Mock(),'fcntl':Mock(),
                    'rclpy.signals':SimpleNamespace(SignalHandlerOptions=None),
                    'tf2_ros':Mock(),'bottle_localize':SimpleNamespace(BottleObserver=None)})
        self.p.boot_id=Mock(return_value='boot-A')
        self.p.observe=Mock(return_value=TARGET)
        self.p.live_console=Mock(return_value=False)
        self.p.time=SimpleNamespace(monotonic=lambda:self.t,sleep=self.advance,time_ns=lambda:101)
        self.t=0
        self.bus=Bus()
        self.station=Mock()
        self.binding={'serial':'mock'}

    def advance(self,seconds):
        self.t+=seconds
        if self.t>20:
            raise AssertionError('timed out')

    def teach(self,stage):
        self.p.teach(stage,self.binding,self.bus,self.station,BOUNDS)

    def route(self):
        self.teach('jaw-open')
        self.bus.pos[15]=2200
        self.teach('jaw-closed')
        self.bus.pos[15]=2000
        self.teach('hover')
        for i in (12,14):
            self.bus.pos[i]+=24
            self.teach('step')
        self.bus.pos[12]=self.bus.pos[14]=2000
        return self.p.read_draft(self.binding)

    def guide(self,*lines):
        with patch('builtins.input',side_effect=lines):
            self.p.guide(self.bus,self.station,self.binding,BOUNDS)

    def test_check_preview_read_only(self):
        self.route()
        draft=self.p.DRAFT.read_bytes()
        self.guide('progress','preview','check','q')
        self.assertEqual(self.p.DRAFT.read_bytes(),draft)
        self.assertFalse(self.p.PROFILE.exists())
        self.assertEqual(self.bus.writes,[])
        self.p.hold.assert_not_called()
        reverse=next(call.kwargs['reverse'] for call in self.p.emit.call_args_list if 'reverse' in call.kwargs)
        self.assertEqual([(x['point'],x['axis']) for x in reverse],[(1,14),(0,12)])
        self.assertEqual(self.p.observe.call_count,2)

    def test_mission_limits(self):
        for x,y,ok in [(.275,-.075,True),(.325,.075,True),(.33194,.003,False),(.30,.076,False)]:
            self.assertEqual(self.p.mission_window(dict(TARGET,x=x,y=y)),ok)

    def test_mission_hover_preserves_draft(self):
        self.route()
        initial=self.p.DRAFT.read_bytes()
        self.p.observe.return_value=dict(TARGET,x=.33194)
        self.guide('mission-hover','q')
        self.assertEqual(initial,self.p.DRAFT.read_bytes())
        self.p.observe.return_value=dict(TARGET,x=.3,y=0.)
        self.guide('mission-hover','q')
        self.assertEqual(len(self.p.read_draft(self.binding)['poses']),1)
        self.assertEqual(self.bus.writes,[])

    def test_reboot_rejects_draft_preserves_copy(self):
        self.route()
        draft=self.p.DRAFT.read_bytes()
        self.p.boot_id.return_value='boot-B'
        with self.assertRaisesRegex(ValueError,'启动标识'):
            self.teach('step')
        self.teach('jaw-open')
        self.assertEqual(next(self.p.ROOT.glob('*.bak.*.json')).read_bytes(),draft)
        self.assertNotIn('poses',self.p.read_draft(self.binding))

    def sealed_restart(self):
        record=self.route()
        self.p.observe.reset_mock()
        self.p.save_record(self.p.PROFILE,dict(record,sealed=True))
        self.p.live_console.return_value=True
        self.p.boot_id.return_value='boot-B'
        self.bus.writes.clear()
        return record

    def test_restart_read_only(self):
        self.sealed_restart()
        original=[f.read_bytes() for f in (self.p.PROFILE,self.p.DRAFT)]
        self.guide('recheck','check','q')
        self.p.observe.assert_called_once()
        self.assertFalse(self.bus.writes)
        self.assertEqual(original,[f.read_bytes() for f in (self.p.PROFILE,self.p.DRAFT)])
        with self.assertRaises(ValueError):
            self.p.read_draft(self.binding)

    def test_restart_mismatch(self):
        draft=self.sealed_restart()
        self.p.save_record(self.p.DRAFT,dict(draft,jaw_closed=2100))
        self.guide('recheck','trial','q')
        self.assertFalse(self.bus.writes)
        self.p.observe.assert_not_called()

    def test_restart_raw_position(self):
        self.sealed_restart()
        self.bus.pos[15]+=4096
        with self.assertRaises(RuntimeError):
            self.guide('recheck')
        self.assertFalse(self.bus.writes)

    def test_restart_cycle(self):
        self.sealed_restart()
        self.p.TrialStation=Mock(return_value=self.station)
        self.p.confirm=Mock(return_value=True)
        self.p.fresh_answer=Mock(return_value=True)
        self.p.observe.return_value=dict(TARGET,frames=3,method='aligned_depth')
        original=self.p.PROFILE.read_bytes()
        self.guide('recheck','trial')
        self.assertEqual(original,self.p.PROFILE.read_bytes())
        self.assertEqual([v for i,v in self.goals() if i==15],[2200,2000])
        self.assertFalse(self.bus.gripping)

    def test_signed_turn_mismatch_before_jog(self):
        self.bus.pos[15]=-12
        with self.assertRaises(RuntimeError):
            self.p.guided_jog(self.bus,self.station,BOUNDS,15,24)
        self.assertEqual(self.bus.writes,[])

    def test_signed_turn_mismatch_before_open(self):
        self.bus.pos[15]=2000-4096
        with self.assertRaises(RuntimeError):
            self.teach('jaw-open')
        self.assertFalse(self.p.DRAFT.exists())

    def test_changed_while_recording(self):
        def drift(t):
            self.bus.pos[11]+=9
        self.p.time.sleep=drift
        with self.assertRaises(RuntimeError):
            self.teach('jaw-open')
        self.assertFalse(self.p.DRAFT.exists())

    def test_stale_goal(self):
        state=self.bus.sample()
        state[15]['goal']+=17
        self.bus.sample=Mock(return_value=state)
        with self.assertRaises(RuntimeError):
            self.teach('jaw-open')

    def test_rejects_partial_invalid_recording(self):
        self.teach('jaw-open')
        draft=self.p.DRAFT.read_bytes()
        self.bus.pos[15]+=64
        self.guide('jaw-closed','j xx yy','hover','progress','q')
        self.assertEqual(self.p.DRAFT.read_bytes(),draft)
        self.assertEqual(self.bus.writes,[])

    def test_invalid_step_no_draft_change(self):
        self.route()
        draft=self.p.DRAFT.read_bytes()
        with self.assertRaises(ValueError):
            self.teach('step')  # returned to hover, two axes differ
        self.assertEqual(self.p.DRAFT.read_bytes(),draft)

    def test_unknown_stage_cannot_seal(self):
        self.route()
        with self.assertRaises(ValueError):
            self.teach('unknown')
        self.assertFalse(self.p.PROFILE.exists())

    def test_legacy_profile_and_mission_arm(self):
        record=self.route()
        record.pop('boot_id')
        record['sealed']=True
        mission=load('mission_arm',{'bottle_pick':self.p,'arm_control':self.p})
        route,moves,*_=mission.validate_profile(record,BOUNDS)
        self.assertEqual(moves,[(12,2024),(14,2024)])
        self.assertEqual(len(route),3)
        with self.assertRaises(ValueError):
            mission.validate_profile({**record,'sealed':False},BOUNDS)

    def test_poor_supply_prevents_trial(self):
        self.route()
        self.bus.voltage=10.9
        with self.assertRaisesRegex(RuntimeError,'11.0'):
            self.guide('trial')
        self.assertEqual(self.bus.writes,[])

    def test_arm_moves_during_vision(self):
        self.route()
        def drift(station):
            self.bus.pos[14]+=18
            return TARGET
        self.p.observe.side_effect=drift
        with self.assertRaisesRegex(RuntimeError,'高位'):
            self.guide('trial')
        self.assertEqual(self.bus.writes,[])
        self.p.hold.assert_not_called()

    def test_wrong_target(self):
        self.route()
        self.p.observe.return_value=dict(TARGET,y=.04)
        with self.assertRaisesRegex(RuntimeError,'示教位置'):
            self.guide('trial')
        self.assertEqual(self.bus.writes,[])

    def test_motion_rechecks_before_writes(self):
        plan=self.p.validate_route(self.route(),BOUNDS)
        self.bus.pos[15]+=13
        with self.assertRaisesRegex(RuntimeError,'15 号'):
            self.p.motion(self.bus,self.station,*plan,TARGET,trial=True)
        self.assertEqual(self.bus.writes,[])
        self.p.hold.assert_not_called()

    def test_missing_clamp_confirmation(self):
        self.route()
        self.p.confirm=Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError,'停止闭爪'):
            self.guide('trial')
        self.assertEqual(self.p.confirm.call_args.args[3],'CLAMP')
        self.assertFalse(self.p.PROFILE.exists())
        self.assertFalse(any(i==15 and addr==116 for i,addr,v in self.bus.writes))

    def test_reverse_path_guard_keeps_grip(self):
        plan=self.p.validate_route(self.route(),BOUNDS)
        def drift(message,**info):
            if info.get('phase')=='抬升' and info.get('id')==14:
                self.bus.pos[11]=2021
        self.p.emit.side_effect=drift
        with self.assertRaisesRegex(RuntimeError,'抬升前实际姿态'):
            self.p.motion(self.bus,self.station,*plan,TARGET)
        self.assertEqual([v for i,a,v in self.bus.writes if i==15 and a==116],[2200])
        self.assertNotIn((12,116,2000),self.bus.writes)
        self.assertFalse(self.p.PROFILE.exists())

    def test_reverse_normal_order(self):
        plan=self.p.validate_route(self.route(),BOUNDS)
        self.p.motion(self.bus,self.station,*plan,TARGET)
        goals=[(i,v) for i,a,v in self.bus.writes if a==116]
        self.assertEqual(goals,[(12,2024),(14,2024),(15,2200),(14,2000),(12,2000)])


    def test_rejects_false_closed_hold_both_directions(self):
        for sign in (1,-1):
            closed=2000+200*sign
            contact=self.p.ContactCheck(2000,closed,sign)
            motor=dict(pos=closed-18*sign,goal=2000,current_ticks=18*sign)
            self.assertFalse(any(contact.observe(motor) for _ in range(6)))
            motor['goal']=closed
            self.assertEqual([contact.observe(motor) for _ in range(5)],[False]*4+[True])
            contact.check_hold(motor)
            for distance in (10,0,-1):
                with self.assertRaises(RuntimeError):
                    contact.check_hold(dict(motor,pos=closed-distance*sign))

    def test_small_step_must_move(self):
        no_motion=Mock()
        expected=tuple(self.bus.pos.values())
        for delta in (6,-12):
            with self.assertRaisesRegex(RuntimeError,'未跟上'):
                self.p.follow_step(self.bus.sample,no_motion,None,2000,12,2000+delta,'测试',expected)

    def prepare_return(self):
        record=self.route()
        plan=self.p.validate_route(record,BOUNDS)
        contact=self.p.motion(self.bus,self.station,*plan,TARGET)
        self.bus.writes.clear()
        self.p.observe=Mock(return_value=dict(TARGET,frames=3,method='aligned_depth'))
        self.p.live_console.return_value=True
        self.p.fresh_answer=Mock(return_value=True)
        contact.return_session=self.station
        return self.p.PlaceBack(self.bus,self.station,contact,record,plan)

    def goals(self):
        return [(i,v) for i,a,v in self.bus.writes if a==116]

    def test_place_and_return_once(self):
        session=self.prepare_return()
        session.run()
        self.assertEqual([call.args[0] for call in self.p.fresh_answer.call_args_list],
                         ['PLACE','SUPPORTED','CLEAR'])
        self.assertEqual(self.goals(),[(12,2024),(14,2024),(15,2000),(14,2000),(12,2000)])
        self.assertEqual(self.p.observe.call_count,3)
        self.assertTrue(all(a in (108,112,116) for i,a,v in self.bus.writes))
        writes=list(self.bus.writes)
        with self.assertRaises(RuntimeError):
            session.run()
        self.assertEqual(self.bus.writes,writes)

    def simulated_release(self,speed,load=0):
        s=self.prepare_return()
        s.opening=5213
        s.contact.opening=5213
        s.contact.closed=6297
        s.contact.contact=6270
        self.bus.pos.update(dict(zip(IDS,s.route[-1])))
        self.bus.pos[15]=6270
        original=self.bus.sample
        start=self.t
        def read(*args,**kwargs):
            row=original()
            if self.bus.gripping:
                row[15].update(goal=6297)
            else:
                pos=max(5213,6270-int((self.t-start)*speed))
                row[15].update(pos=pos,goal=5213,current_ticks=load)
                self.bus.pos[15]=pos
            return row
        self.bus.sample=read
        return s,start

    def test_realistic_long_release(self):
        session,t=self.simulated_release(140)
        session.open_supported()
        self.assertFalse(session.carrying)
        self.assertGreater(self.t-t,6.)
        self.assertLess(self.t-t,9.1)
        self.assertEqual(self.goals(),[(15,5213)])
        self.assertEqual(self.bus.writes[-2:],[(15,108,3),(15,112,3)])

    def profile_release(self,profile_speed,blocked=False):
        session,start=self.simulated_release(0)
        self.bus.operating_modes={15:5}
        self.bus.pos[15]=session.contact.contact=5675
        read=self.bus.read
        sample=self.bus.sample
        def profile():
            if self.bus.gripping:
                return 6297
            return max(5213,6297-int((self.t-self.open_command_time)*profile_speed))
        write=self.bus.write
        def stamp(i,a,w,v):
            if i==15 and a==116 and v==5213:
                self.open_command_time=self.t
            write(i,a,w,v)
        self.bus.write=stamp
        self.bus.read=lambda i,a,w:profile() if a==140 else read(i,a,w)
        def observe(*args,**kwargs):
            row=sample(*args,**kwargs)
            pos=5675 if blocked else min(5675,profile())
            row[15].update(pos=pos,current_ticks=64 if pos==5675 else 0)
            self.bus.pos[15]=pos
            return row
        self.bus.sample=observe
        return session,start

    def test_release_from_compressed_grip(self):
        s,t=self.profile_release(140)
        s.open_supported()
        self.assertFalse(s.carrying)
        self.assertGreater(self.t-t,7.)
        self.assertEqual(self.goals(),[(15,5213)])

    def test_frozen_trajectory_stops(self):
        s,t=self.profile_release(0)
        with self.assertRaisesRegex(RuntimeError,'进展不足'):
            s.open_supported()
        self.assertLess(self.t-self.open_command_time,1.3)
        self.assertTrue(s.carrying)

    def test_frozen_jaw_after_take_up_stops(self):
        s,t=self.profile_release(140,blocked=True)
        with self.assertRaisesRegex(RuntimeError,'进展不足'):
            s.open_supported()
        self.assertLess(self.t-self.open_command_time,5.8)
        self.assertTrue(s.carrying)

    def test_blocked_release_holds_in_place(self):
        session,t=self.simulated_release(0)
        with self.assertRaisesRegex(RuntimeError,'松爪进展不足'):
            session.open_supported()
        self.assertLess(self.t-t,1.3)
        self.assertTrue(session.carrying)
        self.assertEqual(self.goals()[-1],(15,6270))

    def test_open_but_loaded_cannot_retreat(self):
        session,t=self.simulated_release(180,12)
        with self.assertRaisesRegex(RuntimeError,'松爪超时'):
            session.open_supported()
        self.assertTrue(session.carrying)
        self.assertLess(self.t-t,9.2)

    def test_release_deadline_bounded(self):
        self.assertEqual(self.p.release_timeout(400,False),6.)
        self.assertEqual(self.p.release_timeout(1084,True),6.)
        self.assertEqual(self.p.release_timeout(2300,False),11.)
        self.assertAlmostEqual(self.p.release_timeout(1084,False),9.205,places=2)

    def test_stopped_open_cycle(self):
        self.run_stopped_cycle(True)

    def test_stopped_open_check_is_read_only(self):
        self.run_stopped_cycle(False)

    def run_stopped_cycle(self,operator):
        original=self.prepare_return()
        p=self.p
        plan=(original.route,original.moves,2000,2200,1)
        self.bus.operating_modes={15:5}
        self.bus.pos.update(dict(zip(IDS,original.route[-1])))
        self.bus.pos[15]=2095
        self.bus.gripping=False
        read=self.bus.read
        self.bus.read=lambda i,a,w:self.bus.pos[15] if a==140 else read(i,a,w)
        p.PROFILE.write_text('profile')
        fix=dict(TARGET,frames=3,method='aligned_depth',stamp_ns=70)
        p.save_open_stop(self.bus.sample(),fix,'test')
        p.observe.return_value=dict(fix,stamp_ns=95)
        p.TrialStation=type(self.station)
        task=p.StoppedRelease(self.bus,self.station,{'target':TARGET},plan)
        self.bus.pos[15]+=12
        with self.assertRaises(RuntimeError):
            task.resume(operator)
        self.assertFalse(self.goals())
        self.bus.pos[15]-=12
        task.resume(operator)
        self.assertEqual(self.goals(),[(15,2000),(14,2000),(12,2000)] if operator else [])
        self.assertEqual(p.STOPPED_OPEN.exists(),not operator)
        if operator:
            with self.assertRaises(RuntimeError):
                p.StoppedRelease(self.bus,self.station,{'target':TARGET},plan)

    def test_open_stop_diagnostics(self):
        for where,traj,pos,current in [('内部轨迹反向',6302,5673,65),
                                       ('夹爪继续闭合',6297,5678,65),
                                       ('电流超限',6297,5673,69)]:
            with self.assertRaisesRegex(self.p.OpeningStop,where):
                self.p.guard_opening(5673,pos,current,1,traj,624,.03)

    def test_reject_unbound_session(self):
        session=self.prepare_return()
        session.contact.return_session=Mock()
        with self.assertRaises(RuntimeError):
            session.run()
        self.assertFalse(self.bus.writes)

    def test_noninteractive_trial_keeps_high_hold(self):
        self.route()
        self.p.TrialStation=Mock(side_effect=AssertionError('no terminal'))
        self.p.PlaceBack=Mock(side_effect=AssertionError('no return'))
        self.p.confirm=Mock(return_value=True)
        self.guide('trial')
        self.assertTrue(self.bus.gripping)
        self.assertEqual([v for i,v in self.goals() if i==15],[2200])

    def test_interactive_needs_lift_confirmation(self):
        self.route()
        self.p.live_console.return_value=True
        self.p.TrialStation=Mock(return_value=self.station)
        self.p.PlaceBack=Mock(side_effect=AssertionError('no return'))
        self.p.confirm=Mock(side_effect=[True,False])
        self.guide('trial')
        self.assertTrue(self.bus.gripping)
        self.assertFalse(self.p.PROFILE.exists())
        self.assertEqual([v for i,v in self.goals() if i==15],[2200])

    def test_interactive_support_required(self):
        self.route()
        self.p.observe.return_value=dict(TARGET,frames=3,method='aligned_depth')
        self.p.live_console.return_value=True
        self.p.TrialStation=Mock(return_value=self.station)
        self.p.confirm=Mock(return_value=True)
        self.p.fresh_answer=Mock(side_effect=[True,False])
        self.guide('trial')
        self.assertEqual(self.goals()[-2:],[(12,2024),(14,2024)])
        self.assertTrue(self.bus.gripping)
        self.assertEqual([v for i,v in self.goals() if i==15],[2200])
        self.station.node.destroy_subscription.assert_called_once()

    def test_guided_interactive_full_return(self):
        self.route()
        self.p.live_console.return_value=True
        self.p.TrialStation=Mock(return_value=self.station)
        self.p.confirm=Mock(return_value=True)
        self.p.fresh_answer=Mock(return_value=True)
        self.p.observe.return_value=dict(TARGET,frames=3,method='aligned_depth')
        self.guide('trial')
        self.assertEqual([call.args[3] for call in self.p.confirm.call_args_list],['CLAMP','LIFTED'])
        self.assertEqual([call.args[0] for call in self.p.fresh_answer.call_args_list],
                         ['PLACE','SUPPORTED','CLEAR'])
        self.assertEqual([v for i,v in self.goals() if i==15],[2200,2000])
        self.assertEqual(self.bus.pos,{i:2000 for i in IDS})
        self.assertFalse(self.bus.gripping)
        self.station.node.destroy_subscription.assert_called_once()

    def test_mission_motion_has_no_placement_prompt(self):
        plan=self.p.validate_route(self.route(),BOUNDS)
        self.p.live_console.return_value=True
        self.p.confirm=Mock(return_value=True)
        self.p.fresh_answer=Mock(side_effect=AssertionError('no placement'))
        contact=self.p.motion(self.bus,self.station,*plan,TARGET,trial=True,event=Mock())
        self.assertIsNone(contact.return_session)
        self.assertTrue(self.bus.gripping)
        self.p.fresh_answer.assert_not_called()

    def test_cancel_placement_no_writes(self):
        session=self.prepare_return()
        self.p.fresh_answer.return_value=False
        session.run()
        self.assertTrue(self.bus.gripping)
        self.assertEqual(self.bus.writes,[])

    def test_cancel_retreat_holds_open(self):
        session=self.prepare_return()
        self.p.fresh_answer.side_effect=[True,True,False]
        session.run()
        self.assertEqual(self.goals(),[(12,2024),(14,2024),(15,2000)])

    def test_reject_moved_bottle_before_open(self):
        session=self.prepare_return()
        self.p.observe.return_value=dict(TARGET,x=.42,method='aligned_depth',frames=3)
        with self.assertRaisesRegex(RuntimeError,'瓶身三维'):
            session.run()
        self.assertTrue(self.bus.gripping)
        self.assertEqual(self.goals(),[(12,2024),(14,2024)])

    def test_missing_depth_before_support(self):
        session=self.prepare_return()
        self.p.observe.side_effect=self.p.DepthUnavailable('no frames')
        with self.assertRaises(self.p.DepthUnavailable):
            session.run()
        self.assertEqual(self.goals(),[(12,2024),(14,2024)])
        self.assertEqual(self.p.observe.call_count,3)
        self.assertEqual([c.args[0] for c in self.p.fresh_answer.call_args_list],['PLACE'])

    def test_vision_recovery_keeps_session(self):
        session=self.prepare_return()
        ok=self.p.observe.return_value
        fail=self.p.DepthUnavailable('no frames')
        self.p.observe.side_effect=[fail,ok,fail,ok,ok,ok]
        session.run()
        self.assertEqual([c.args[0] for c in self.p.fresh_answer.call_args_list],
                         ['PLACE','SUPPORTED','SUPPORTED','CLEAR'])
        self.assertEqual(self.goals(),[(12,2024),(14,2024),(15,2000),(14,2000),(12,2000)])

    def test_no_retry_for_other_errors(self):
        session=self.prepare_return()
        self.p.observe.side_effect=RuntimeError('dock')
        with self.assertRaisesRegex(RuntimeError,'dock'):
            session.run()
        self.assertEqual(self.p.observe.call_count,1)
        self.assertTrue(self.bus.gripping)

    def test_reject_stale_feedback_before_retreat(self):
        session=self.prepare_return()
        self.p.observe.side_effect=[self.p.observe.return_value]*2+[dict(TARGET,frames=2,method='aligned_depth')]
        with self.assertRaisesRegex(RuntimeError,'瓶身三维'):
            session.run()
        self.assertEqual(self.goals(),[(12,2024),(14,2024),(15,2000)])

    def test_abort_during_confirmation(self):
        session=self.prepare_return()
        def loses_grip(word,prompt,check):
            self.bus.gripping=False
            check()
        self.p.fresh_answer.side_effect=loses_grip
        with self.assertRaisesRegex(RuntimeError,'夹持反馈'):
            session.run()
        self.assertEqual(self.bus.writes,[])

    def test_abort_when_voltage_drops(self):
        session=self.prepare_return()
        self.bus.voltage=10.9
        with self.assertRaisesRegex(RuntimeError,'11.0'):
            session.run()
        self.assertEqual(self.bus.writes,[])

    def test_abort_on_disconnect_in_lowering(self):
        session=self.prepare_return()
        def disconnected():
            if self.goals():
                raise ConnectionError('lost')
        self.station.verify.side_effect=disconnected
        with self.assertRaises(ConnectionError):
            session.run()
        self.assertTrue(self.bus.gripping)
        self.assertTrue(all(i==12 for i,v in self.goals()))
        self.assertEqual(self.bus.writes[-2:],[(12,108,3),(12,112,3)])

    def test_odometry_drift_latches(self):
        station=self.p.TrialStation.__new__(self.p.TrialStation)
        station.origin=station.stamp=None
        station.invalid=False
        station.station=Mock()
        station.node=Mock()
        station.node.get_clock().now().nanoseconds=5_000_000_000
        self.p.live_console.return_value=True
        point=SimpleNamespace(x=0.,y=0.)
        q=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)
        pose=SimpleNamespace(position=point,orientation=q)
        header=SimpleNamespace(frame_id='odom',stamp=SimpleNamespace(sec=5,nanosec=0))
        msg=SimpleNamespace(header=header,child_frame_id='base_link',pose=SimpleNamespace(pose=pose))
        station.update(msg)
        station.verify()
        point.x=.010
        station.update(msg)
        point.x=0.
        station.update(msg)
        with self.assertRaisesRegex(RuntimeError,'里程计'):
            station.verify()

    def test_terminal_rejects_stale_input_or_eof(self):
        self.p.live_console.return_value=True
        tty=Mock(TCIFLUSH=1,ICANON=2)
        tty.tcgetattr.return_value=[0,0,0,2]
        self.p.sys=SimpleNamespace(stdin=Mock())
        self.p.sys.stdin.fileno.return_value=9
        self.p.select=Mock()
        self.p.select.select.return_value=([9],[],[])
        self.p.os=Mock()
        self.p.os.read.side_effect=[b'',b'CLEAR\n',b'PLACE\n']
        with patch.dict(sys.modules,{'termios':tty}),patch('builtins.print'):
            self.assertFalse(self.p.fresh_answer('PLACE','',Mock()))
            self.assertFalse(self.p.fresh_answer('PLACE','',Mock()))
            self.assertTrue(self.p.fresh_answer('PLACE','',Mock()))
        self.assertEqual(tty.tcflush.call_count,3)

    def test_terminal_timeout_rechecks_feedback(self):
        self.p.live_console.return_value=True
        tty=Mock(TCIFLUSH=1,ICANON=2)
        tty.tcgetattr.return_value=[0,0,0,2]
        self.p.sys=SimpleNamespace(stdin=Mock())
        self.p.select=Mock()
        def timeout(*args):
            self.t+=.1
            return [],[],[]
        self.p.select.select.side_effect=timeout
        check=Mock()
        with patch.dict(sys.modules,{'termios':tty}),patch('builtins.print'):
            self.assertFalse(self.p.fresh_answer('SUPPORTED','',check))
        self.assertGreaterEqual(self.t,30.)
        self.assertGreaterEqual(check.call_count,299)


if __name__=='__main__':
    unittest.main()
