#!/usr/bin/env python3
"""Check the PICO SDK wire schema, PDT1 envelope and ROS axis/validity contract."""
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch
import rospy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from pico_input.adapter import decode_datagram, HEADER
from pico_input import rigid, body_tracking_extended_pb2 as proto

packet=subprocess.check_output([sys.argv[1]])
msg=proto.VRData.FromString(packet)
f=msg.rigid_frame
pdt=HEADER.pack(b"PDT1",HEADER.size,1,1,0,0,b"0"*16,0,0,13,0,0,len(packet),0)
with patch.object(rospy.Time,"now",return_value=rospy.Time(1)):
    for raw in (packet,pdt+packet):
        decoded,_,_=decode_datagram(raw)
        result=rigid.convert(decoded,8888)
        assert list(result.pose_valid)==[False,True,True]
        assert list(result.twist_valid)==[True,True,False]
        assert (result.pose_time_ns,result.send_time_ns,result.receive_time_ns)==(1234567,987654,8888)
        assert result.pose[1].position.x==.5 and result.twist[1].angular.y==.2
        assert result.frame_seq==13 and result.tracking_epoch==3
    f.pose_time_domain=proto.POSE_TIME_DOMAIN_UNKNOWN
    try:
        rigid.convert(msg,8888)
    except ValueError:
        pass
    else:
        raise AssertionError("accepted unknown source clock")
print("PASS rigid PICO bare/PDT1, independent poses/twists, robot axes and three clocks")
