import pyvisa
from time import sleep
import pyvisa_py.protocols.hislip as hislip

orig_init = hislip.RxHeader.__init__
def debug_init(self, *args, **kwargs):
    try:
        orig_init(self, *args, **kwargs)
    except AssertionError:
        print(
            f"HiSLIP Header Mismatch -> "
            f"msg_type: {self.msg_type}, "
            f"control_code: {self.control_code}, "
        )
        raise

hislip.RxHeader.__init__ = debug_init

rm = pyvisa.ResourceManager("@py")
inst = rm.open_resource('tcpip::192.168.1.12::hislip0')
inst.timeout = 2000
inst.read_termination = '\n'
inst.write_termination = '\n'


inst.write('VOLT 1')
sleep(0.01)
print(inst.query('*IDN?'))
sleep(0.01)
print(inst.query('SYST:ERR?'))
sleep(0.01)
inst.close()