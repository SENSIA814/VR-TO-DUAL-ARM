import copy
import unittest
from openarm_motion.feedback import motor_table


def snapshot():
    return dict(buses=[dict(name='can'+str(c),openarm=True,channel=c,up=True,state='ERROR-ACTIVE',
        motors=[dict(id=i,position_rad=.01*i,status=0,fresh=True,confirmed=True,age_ms=20) for i in range(1,9)]) for c in [0,1]])


class PartialFeedbackTests(unittest.TestCase):
    def test_missing_left_chain_does_not_hide_the_other_nine_motors(self):
        snap=snapshot();snap['buses'][1]['motors']=snap['buses'][1]['motors'][:1]
        rows=motor_table(snap,True)
        self.assertEqual(len(rows),16);self.assertEqual(sum(m['available'] for m in rows.values()),9)
        self.assertEqual(rows['openarm_left_joint2']['display_status'],'无反馈')
        self.assertEqual(rows['openarm_right_joint7']['display_status'],'未使能')
    def test_stale_snapshot_cannot_look_like_live_feedback(self):
        rows=motor_table(snapshot(),False)
        self.assertFalse(any(m['available'] for m in rows.values()))
        self.assertTrue(all(m['display_status']=='连接中断' for m in rows.values()))
    def test_missing_bad_and_ambiguous_data_stays_unavailable(self):
        for edit in ['age','nan','identity','bus','ambiguous']:
            snap=snapshot();bus=snap['buses'][0];m=bus['motors'][0]
            if edit=='age':m['age_ms']=400
            elif edit=='nan':m['position_rad']=float('nan')
            elif edit=='identity':m['confirmed']=False
            elif edit=='bus':bus['state']='BUS-OFF'
            elif edit=='ambiguous':snap['buses'].append(copy.deepcopy(bus))
            with self.subTest(edit=edit):self.assertFalse(motor_table(snap,True)['openarm_right_joint1']['available'])
    def test_disconnected_start_still_has_sixteen_named_rows(self):
        rows=motor_table(None,False)
        self.assertEqual(len(rows),16);self.assertFalse(any(m['available'] for m in rows.values()))


if __name__=='__main__':unittest.main()
