# CAN layout derived from Copyright 2025 Enactic, Inc., Apache-2.0.
"""MIT frame layout ported from the user's OpenArm CAN C++ encoder."""
import math
import struct


def packet(mid,data,fd=False):
    # Match original DMCANDevice::create_canfd_frame: CANFD_BRS=0x01.
    return struct.pack('=IBB2x',mid,8,1 if fd else 0)+data.ljust(64 if fd else 8,b'\0')


def command(mid,enable,fd=False):
    return packet(mid,b'\xff'*7+bytes([0xfc if enable else 0xfd]),fd)


def mit(mid,q,v,kp,kd,limits,fd=False,*,torque_ff=0.):
    def number(x,low,high,bits):
        if not math.isfinite(x) or not low<=x<=high:raise ValueError('MIT command outside motor protocol bounds')
        return int((x-low)/(high-low)*((1<<bits)-1))
    p=number(q,-limits[0],limits[0],16);s=number(v,-limits[1],limits[1],12)
    k=number(kp,0,500,12);d=number(kd,0,5,12);t=number(torque_ff,-limits[2],limits[2],12)
    return packet(mid,bytes([p>>8,p&255,s>>4,((s&15)<<4)|(k>>8),k&255,d>>4,((d&15)<<4)|(t>>8),t&255]),fd)
