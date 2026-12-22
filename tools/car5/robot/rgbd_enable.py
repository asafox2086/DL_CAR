#!/usr/bin/env python3
"""Apply and verify a temporary close-range RGB-D camera configuration."""
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import GetParameters, ListParameters, SetParametersAtomically
from std_srvs.srv import Trigger


NEAR = {'camera.i_pipeline_type': 'RGBD', 'rgb.i_fps': 10.0, 'rgb.i_preview_size': 480,
        'stereo.i_extended_disp': True, 'stereo.i_subpixel': False}


def service(node, kind, name, request):
    client = node.create_client(kind, '/oakd/' + name)
    try:
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError(f'相机服务 /oakd/{name} 不在线')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=18)
        if not future.done():
            raise RuntimeError(f'相机服务 /oakd/{name} 未回应')
        return future.result()
    finally:
        node.destroy_client(client)


def trigger(node, name):
    result = service(node, Trigger, name, Trigger.Request())
    if not result.success:
        raise RuntimeError(f'{name} 失败：{result.message}')


def get(node):
    listing = service(node, ListParameters, 'list_parameters', ListParameters.Request(depth=5))
    declared = set(listing.result.names)
    names = [name for name in NEAR if name in declared]
    if not names:
        raise RuntimeError('相机没有返回可检查的参数')
    result = service(node, GetParameters, 'get_parameters', GetParameters.Request(names=names))
    if len(result.values) != len(names):
        raise RuntimeError('读取相机参数失败，未改动相机设置')
    return {key: Parameter.from_parameter_msg(ParameterMsg(name=key,value=value)).value
            for key, value in zip(names, result.values) if value.type}


def set_values(node, values):
    request = SetParametersAtomically.Request(parameters=[
        Parameter(name,value=value).to_parameter_msg()
        for name,value in values.items()
    ])
    result = service(node, SetParametersAtomically, 'set_parameters_atomically', request)
    if not result.result.successful:
        raise RuntimeError(result.result.reason)


def main():
    rclpy.init()
    node = rclpy.create_node('tb4_rgbd_near')
    try:
        original = get(node)
        if original == NEAR:
            print('【相机】近距 RGB-D 参数已配置，继续验证实时数据。', flush=True)
            return
        print('【相机】正在切换近距 RGB-D，网页画面会短时中断。', flush=True)

        def restart(values):
            trigger(node, 'stop_camera')
            set_values(node, values)
            trigger(node, 'start_camera')

        try:
            # The RGB-only pipeline does not declare stereo parameters. Start
            # RGB-D with the currently declared parameters before tuning stereo.
            if original.keys() != NEAR.keys():
                if 'camera.i_pipeline_type' not in original:
                    raise RuntimeError('驱动没有声明相机模式参数')
                restart({name: value for name, value in NEAR.items() if name in original})
            active = get(node)
            missing = NEAR.keys() - active.keys()
            if missing:
                raise RuntimeError('RGB-D 启动后仍缺少参数：' + ', '.join(sorted(missing)))
            if active != NEAR:
                restart(NEAR)
        except Exception:
            try:
                restart(original)
            except Exception as restore:
                print(f'【待处理】相机配置未能恢复：{restore}', flush=True)
            raise
        print('【相机】配置已应用，继续验证实时数据。', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError) as error:
        print(f'【停止】{error}', flush=True)
        raise SystemExit(2)
