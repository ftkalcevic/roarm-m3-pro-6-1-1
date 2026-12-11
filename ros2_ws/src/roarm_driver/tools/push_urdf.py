#!/usr/bin/env python3
"""Push a URDF file to robot_state_publisher's robot_description parameter, without restarting.

Usage: push_urdf.py <file.urdf>   (Lichtblick/Foxglove pick up the republished /robot_description)
"""
import sys, rclpy
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
rclpy.init(); n=rclpy.create_node('urdf_pusher')
c=n.create_client(SetParameters,'/robot_state_publisher/set_parameters')
if not c.wait_for_service(timeout_sec=5): print("service not available"); sys.exit(1)
req=SetParameters.Request(parameters=[Parameter(name='robot_description',
    value=ParameterValue(type=ParameterType.PARAMETER_STRING,string_value=open(sys.argv[1]).read()))])
f=c.call_async(req); rclpy.spin_until_future_complete(n,f,timeout_sec=10)
r=f.result(); print("result:", [(x.successful, x.reason) for x in r.results] if r else "timeout")
rclpy.shutdown()
