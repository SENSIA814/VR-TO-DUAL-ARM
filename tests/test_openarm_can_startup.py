"""Cold-start CAN configuration without opening sockets or touching hardware."""
import copy
import subprocess
import unittest
from unittest.mock import patch
from openarm_s600 import configure_can


PORTS=[dict(interface='can0',channel=0,usb_path='/test/peak',driver='peak_usb'),
       dict(interface='can1',channel=1,usb_path='/test/peak',driver='peak_usb')]


def link(up=True):
    return dict(flags=['UP'] if up else [],mtu=72 if up else 16,
        linkinfo=dict(info_data=dict(state='ERROR-ACTIVE' if up else 'STOPPED',
            bittiming=dict(bitrate=1000000 if up else 0),
            data_bittiming=dict(bitrate=5000000 if up else 0))))


class CANStartupTests(unittest.TestCase):
    def setUp(self):
        self.identify=patch.object(configure_can,'identify',return_value=PORTS).start()
        self.info=patch.object(configure_can,'link_info').start()
        self.run=patch.object(configure_can.subprocess,'run').start()
        self.addCleanup(patch.stopall)
    def test_reboot_down_pair_is_configured_and_verified(self):
        self.info.side_effect=[link(False),link(False),link(),link()]
        result=configure_can.configure(apply=True)
        self.assertTrue(result['ready']);self.assertEqual(result['configured'],['can0','can1'])
        commands=[c.args[0] for c in self.run.call_args_list]
        self.assertEqual(commands,[
            ['sudo','-n','ip','link','set',name,*suffix]
            for name in ['can0','can1'] for suffix in [
                ['type','can','bitrate','1000000','dbitrate','5000000','fd','on'],['up']]])
    def test_healthy_live_ports_are_never_reconfigured(self):
        self.info.return_value=link()
        result=configure_can.configure(apply=True)
        self.assertTrue(result['ready']);self.assertEqual(result['configured'],[])
        self.run.assert_not_called()
    def test_only_the_down_port_is_changed(self):
        self.info.side_effect=[link(),link(False),link(),link()]
        result=configure_can.configure(apply=True)
        self.assertEqual(result['configured'],['can1'])
        self.assertTrue(all(c.args[0][5]=='can1' for c in self.run.call_args_list))
    def test_entire_pair_validated_before_any_mutation(self):
        bad=link();bad['linkinfo']['info_data']['data_bittiming']['bitrate']=2000000
        self.info.side_effect=[link(False),bad]
        with self.assertRaisesRegex(RuntimeError,'already UP'):configure_can.configure(apply=True)
        self.run.assert_not_called()
    def test_bus_off_is_not_reset(self):
        bad=link();bad['linkinfo']['info_data']['state']='BUS-OFF'
        self.info.side_effect=[bad,link()]
        with self.assertRaises(RuntimeError):configure_can.configure(apply=True)
        self.run.assert_not_called()
    def test_readonly_does_not_raise_interfaces(self):
        self.info.return_value=link(False)
        result=configure_can.configure()
        self.assertFalse(result['ready']);self.run.assert_not_called()
    def test_failed_privilege_and_failed_readback_do_not_claim_ready(self):
        self.info.return_value=link(False)
        self.run.side_effect=subprocess.CalledProcessError(1,['sudo','-n','ip'])
        with self.assertRaises(subprocess.CalledProcessError):configure_can.configure(apply=True)
        self.assertEqual(self.run.call_count,1)
        self.run.side_effect=None
        self.assertFalse(configure_can.configure(apply=True)['ready'])


if __name__=='__main__':unittest.main()
