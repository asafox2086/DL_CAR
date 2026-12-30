"""Adapter to a locally commissioned MoveIt planning scene."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET


class SceneUnavailable(RuntimeError):
    pass


def create_checker(root, config, arm, station):
    path = Path(root) / 'arm_planning_calibration.json'
    calibration = json.loads(path.read_text())
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from moveit_msgs.srv import GetStateValidity

    node = station.node

    def call(client, request, timeout=2.):
        client.wait_for_service(timeout_sec=timeout)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        return future.result()

    parameters = node.create_client(GetParameters, calibration['description_service'])
    request = GetParameters.Request()
    request.names = ['robot_description']
    response = call(parameters, request)
    description = response.values[0].string_value if response and response.values else ''
    model = ET.fromstring(description)
    joints = {j.attrib['name']: j for j in model.findall('joint')}
    mappings = calibration['motor_mappings']
    names = [mappings[str(i)]['joint'] for i in range(11, 16)]
    limits = []
    for i in range(11, 16):
        lo, hi = mappings[str(i)]['tick_limits']
        limits.append((lo, hi))

    validity = node.create_client(GetStateValidity, calibration['validity_service'])

    def convert(tick, samples):
        for (a, x), (b, y) in zip(samples, samples[1:]):
            if a <= tick <= b:
                return x + (y - x) * (tick - a) / (b - a)
        return samples[-1][1] if tick > samples[-1][0] else samples[0][1]

    def valid(q):
        station.verify()
        positions = [convert(tick, mappings[str(i)]['samples']) for i, tick in zip(range(11, 16), q)]
        for name, p in zip(names, positions):
            limit = joints[name].find('limit')
            if limit is not None and 'lower' in limit.attrib and not float(limit.attrib['lower']) <= p <= float(limit.attrib['upper']):
                return False
        req = GetStateValidity.Request()
        # Empty group checks the whole robot.
        req.group_name = ''
        req.robot_state.is_diff = True
        req.robot_state.joint_state.name = names
        req.robot_state.joint_state.position = positions
        result = call(validity, req)
        return bool(result.valid) if result is not None else False

    return valid, limits
