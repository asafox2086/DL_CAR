"""Adapter to a locally commissioned MoveIt planning scene. Never guesses a mount.
The external scene owns arm meshes, robot body, sensors, floor and their transforms.
"""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

class SceneUnavailable(RuntimeError):pass

def create_checker(root, config, arm, station):
    path=Path(root)/'arm_planning_calibration.json'
    if not path.is_file():
        raise SceneUnavailable('尚缺本车安装标定和完整碰撞模型，不能从未记录姿态规划；不会直接转向初始角度')
    calibration=json.loads(path.read_text())
    if calibration.get('mac')!=config['mac'] or calibration.get('serial')!=config['serial']:
        raise SceneUnavailable('安装标定不属于本车，请核对本车模型')
    if calibration.get('modes')!=config['modes'] or calibration.get('offsets')!=config['offsets']:
        raise SceneUnavailable('舵机方向或零点与安装标定不一致')
    if not calibration.get('mount_verified') or not calibration.get('joint_mapping_verified'):
        raise SceneUnavailable('安装位置或关节映射尚未实物核对')
    try:
        import rclpy
        from rcl_interfaces.srv import GetParameters
        from moveit_msgs.srv import GetStateValidity,GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents
    except ImportError as error:
        raise SceneUnavailable('未安装 MoveIt 碰撞检查接口，不能执行动态归位') from error
    node=station.node
    def call(client,request,timeout=2.):
        if not client.wait_for_service(timeout_sec=timeout):raise SceneUnavailable('碰撞检查服务未就绪：'+client.srv_name)
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done() or future.result() is None:raise SceneUnavailable('碰撞检查服务超时')
        return future.result()
    parameters=node.create_client(GetParameters,calibration['description_service'])
    request=GetParameters.Request();request.names=['robot_description']
    response=call(parameters,request)
    description=response.values[0].string_value if response.values else ''
    if hashlib.sha256(description.encode()).hexdigest()!=calibration['robot_description_sha256']:
        raise SceneUnavailable('正在运行的模型与本车标定模型不一致')
    model=ET.fromstring(description)
    joints={j.attrib['name']:j for j in model.findall('joint')}
    links={l.attrib['name']:l for l in model.findall('link')}
    required=calibration['collision_links']
    if set(required)!=set(('arm','body','lidar','camera')):
        raise SceneUnavailable('标定缺少机械臂、车壳、雷达或相机碰撞模型')
    for names in required.values():
        if not names or any(name not in links or not links[name].findall('collision') for name in names):
            raise SceneUnavailable('运行模型缺少已配置的碰撞几何体')
    scene=node.create_client(GetPlanningScene,calibration['scene_service'])
    request=GetPlanningScene.Request()
    request.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    objects=call(scene,request).scene.world.collision_objects
    found={o.id for o in objects if o.primitives or o.meshes or o.planes}
    required_objects=calibration['required_world_objects']
    if not required_objects or not set(required_objects)<=found:
        raise SceneUnavailable('地面或现场障碍物尚未加入碰撞场景')
    mappings=calibration['motor_mappings']
    if set(mappings)!=set(map(str,range(11,16))):raise SceneUnavailable('五个电机的模型关节映射不完整')
    names=[mappings[str(i)]['joint'] for i in range(11,16)]
    if len(set(names))!=5 or any(name not in joints for name in names):raise SceneUnavailable('模型关节名称不匹配')
    limits=[]
    for i in range(11,16):
        m=mappings[str(i)]
        lo,hi=m['tick_limits']
        if not 0<=lo<hi<=4095 or not (arm.read(i,52,4)<=lo<hi<=arm.read(i,48,4)):
            raise SceneUnavailable('模型行程与实际舵机行程不匹配')
        limits.append((lo,hi))
        samples=m['samples']
        if len(samples)<2 or any(not math.isfinite(x) for p in samples for x in p):raise SceneUnavailable('关节映射无效')
        if any(a[0]>=b[0] for a,b in zip(samples,samples[1:])) or samples[0][0]>lo or samples[-1][0]<hi:
            raise SceneUnavailable('关节映射未覆盖规划行程')
    validity=node.create_client(GetStateValidity,calibration['validity_service'])
    def convert(tick,samples):
        for (a,x),(b,y) in zip(samples,samples[1:]):
            if a<=tick<=b:return x+(y-x)*(tick-a)/(b-a)
        raise SceneUnavailable('编码器位置不在已标定的模型映射内')
    def valid(q):
        station.verify()
        positions=[convert(tick,mappings[str(i)]['samples']) for i,tick in zip(range(11,16),q)]
        for name,p in zip(names,positions):
            limit=joints[name].find('limit')
            if limit is not None and 'lower' in limit.attrib and not float(limit.attrib['lower'])<=p<=float(limit.attrib['upper']):return False
        req=GetStateValidity.Request()
        # Empty group checks the whole robot. Do not ignore body and sensor collisions.
        req.group_name=''
        req.robot_state.is_diff=True
        req.robot_state.joint_state.name=names
        req.robot_state.joint_state.position=positions
        return bool(call(validity,req).valid)
    return valid,limits
