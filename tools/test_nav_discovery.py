"""Offline preflight with simulated ROS graph samples, no ROS context or processes."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest
from rclpy.topic_endpoint_info import TopicEndpointInfo

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'desktop'))
import normal_launcher as launcher
import site_runtime as site

UNKNOWN = ('_NODE_NAMESPACE_UNKNOWN_', '_NODE_NAME_UNKNOWN_')
MUX = ('/', 'twist_mux')


def endpoint(identity=MUX, gid=1):
    return TopicEndpointInfo(node_namespace=identity[0], node_name=identity[1],
                             endpoint_gid=[gid] * 16)


mux = endpoint()
unknown = endpoint(UNKNOWN)
foreign = endpoint(('/', 'other'))


@pytest.fixture
def graph(monkeypatch):
    import rclpy
    import ament_index_python.packages as packages

    g = NS(now=0., frames=[[mux]], nodes=list(site.BASE_NODES), extra={}, scans=True,
           wheel=.594, active=False, driver=True, calls=0, checked=False, closed=False)

    def publishers(topic):
        if topic == '/cmd_vel':
            g.calls += 1
            return g.frames[min(g.calls, len(g.frames)) - 1]
        return g.extra.get(topic, [])

    callbacks = []
    node = NS(get_publishers_info_by_topic=publishers,
              get_node_names_and_namespaces=lambda: [(n, '/') for n in g.nodes],
              create_subscription=lambda _, topic, cb, qos: callbacks.append(cb),
              destroy_node=lambda: setattr(g, 'closed', True))

    def spin(node, timeout_sec):
        g.now += .25
        if g.scans:
            for cb in callbacks:
                cb(NS(ranges=[1.]))

    def driver(*args):
        g.checked = True
        if not g.driver:
            raise ValueError('driver mismatch')

    monkeypatch.setattr(launcher, 'time', NS(monotonic=lambda: g.now))
    monkeypatch.setattr(rclpy, 'init', lambda **kw: None)
    monkeypatch.setattr(rclpy, 'create_node', lambda *a, **kw: node)
    monkeypatch.setattr(rclpy, 'spin_once', spin)
    monkeypatch.setattr(rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(launcher, 'verify_env', lambda env: None)
    monkeypatch.setenv('ROBOTBASE_PARAMS_DIR', str(launcher.ROOT/'params'))
    monkeypatch.setattr(packages, 'get_package_prefix', lambda pkg: str(launcher.ROOT/'install'/pkg))
    params = dict(wheel_circumference=.594)
    monkeypatch.setattr(launcher, 'inputs', lambda *a: (
        dict(roboteq_ros2_driver=dict(ros__parameters=params)), {}))
    monkeypatch.setattr(launcher, 'local_check', lambda: None)
    monkeypatch.setattr(launcher, 'launch_process', lambda name: None)
    monkeypatch.setattr(launcher, 'actual_driver', driver)
    monkeypatch.setattr(launcher, 'params', lambda *a, response_timeout=3: dict(
        drive_diagnostics_active_queries=g.active, wheel_circumference=g.wheel))
    g.node = node
    return g


@pytest.mark.parametrize('frames', [[[]]*5 + [[unknown], [mux]], [[mux]], [[unknown]]*10 + [[mux]]])
def test_discovery(graph, frames):
    graph.frames = frames
    launcher.preflight(True)
    assert graph.checked and graph.closed and graph.now == 3 and graph.calls == 13


@pytest.mark.parametrize('frames', [[[unknown]], [[unknown], []], [[]], [[mux], []],
                                   [[mux]]*11 + [[unknown]]])
def test_unresolved_at_deadline(graph, frames):
    graph.frames = frames
    with pytest.raises(ValueError, match='cmd_vel'):
        launcher.preflight(True)
    assert graph.now == 3 and graph.closed and not graph.checked


@pytest.mark.parametrize('frames', [
    [[foreign]], [[foreign, mux]], [[mux, mux]], [[unknown, mux]], [[unknown, unknown]],
    [[endpoint(('/', '_NODE_NAME_UNKNOWN_'))]], [[endpoint(UNKNOWN, 0)]],
    [[unknown], [foreign]], [[unknown], [endpoint(MUX, 2)]],
    [[unknown], [], [endpoint(MUX, 2)]], [[unknown], [endpoint(UNKNOWN, 2)]],
    [[mux], [endpoint(MUX, 2)]],
])
def test_immediate_rejection(graph, frames):
    graph.frames = frames + [[mux]]
    with pytest.raises(ValueError, match='cmd_vel'):
        launcher.preflight(True)
    assert graph.calls == len(frames) and graph.closed and not graph.checked


@pytest.mark.parametrize('name', ['twist_mux', 'roboteq_ros2_driver', 'care_patrol_follower',
                                  'koko_waypoint_follower', 'person_stop_guard', 'bt_navigator',
                                  'controller_server', 'amcl'])
def test_conflicting_node_while_unknown(graph, name):
    graph.frames = [[unknown], [mux]]
    graph.nodes.append(name)
    with pytest.raises(ValueError, match='起動競合'):
        launcher.preflight(True)
    assert graph.calls == 1 and not graph.checked


@pytest.mark.parametrize('topic', ['/stop', '/cmd_vel_direct', '/cmd_vel_nav', '/odom',
                                   '/roboteq/drive_diagnostics', '/navigate_to_pose/_action/status'])
def test_conflicting_topic_while_unknown(graph, topic):
    graph.frames = [[unknown], [mux]]
    graph.extra[topic] = [foreign]
    with pytest.raises(ValueError, match='起動競合'):
        launcher.preflight(True)
    assert graph.calls == 1 and not graph.checked


@pytest.mark.parametrize('key,value,msg', [('scans', False, 'LiDAR'), ('driver', False, 'driver mismatch'),
                                          ('wheel', .6283, '実効設定'), ('active', True, '実効設定'),
                                          ('nodes', ['twist_mux'], '実機基本')])
def test_other_conditions(graph, key, value, msg):
    graph.frames = [[unknown], [mux]]
    setattr(graph, key, value)
    with pytest.raises(ValueError, match=msg):
        launcher.preflight(True)
    assert graph.closed


def test_base_and_common_still_strict(graph):
    graph.frames = [[unknown]]
    assert site.graph_snapshot(graph.node, True, False)[1] == ['publisher:/cmd_vel']
    graph.nodes = []
    with pytest.raises(ValueError, match='起動競合'):
        launcher.preflight(False)
    assert graph.now == .25 and graph.closed


@pytest.fixture
def service(graph, monkeypatch):
    """Exercise the real params/query pair without starting a ROS client."""
    import rclpy
    from rclpy.parameter import Parameter

    g = graph
    g.delay, g.available, g.destroyed, g.requests = 5.002, True, False, []
    g.during = lambda: None
    g.values = [False, .594]
    future = NS(done=lambda: g.done, result=lambda: NS(values=[
        Parameter('test', value=v).get_parameter_value() for v in g.values]))

    def wait(timeout_sec):
        assert timeout_sec == 3
        return g.available

    def request(req):
        g.requests.append(list(req.names))
        return future

    def complete(node, pending, timeout_sec):
        assert pending is future
        g.response_timeout = timeout_sec
        g.during()
        g.now += min(g.delay, timeout_sec)
        rclpy.spin_once(node, timeout_sec=0)  # dispatch simulated scan callbacks
        g.done = g.delay <= timeout_sec

    def create(srv, path):
        assert path == '/roboteq_ros2_driver/get_parameters'
        return NS(wait_for_service=wait, call_async=request)

    g.node.create_client = create
    g.node.destroy_client = lambda client: setattr(g, 'destroyed', True)
    monkeypatch.setattr(launcher, 'params', site.params)
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', complete)
    return g


@pytest.mark.parametrize('delay', [5.002, 8.576, 10.5, 14.9])
def test_delayed_roboteq_reply(service, delay):
    service.delay = delay
    launcher.preflight(True)
    assert service.requests == [['drive_diagnostics_active_queries', 'wheel_circumference']]
    assert service.response_timeout == 15 and service.destroyed and service.closed


@pytest.mark.parametrize('available', [True, False])
def test_no_roboteq_reply(service, available):
    service.available = available
    service.delay = float('inf')
    with pytest.raises(ValueError, match='応答なし' if available else '未接続'):
        launcher.preflight(True)
    assert service.destroyed and service.closed and len(service.requests) == int(available)


@pytest.mark.parametrize('values', [[True, .594], [False, .6283], [False], [False, .594, 1]])
def test_bad_delayed_parameters(service, values):
    service.values = values
    with pytest.raises(ValueError, match='実効設定不一致|zip'):
        launcher.preflight(True)
    assert service.destroyed and service.closed


@pytest.mark.parametrize('key,value,reason', [
    ('scans', False, 'LiDAR'), ('nodes', ['twist_mux'], '実機基本'),
    ('frames', [[]], 'cmd_vel'), ('frames', [[unknown]], 'cmd_vel'),
    ('frames', [[endpoint(MUX, 2)]], 'cmd_vel'), ('extra', {'/stop': [foreign]}, '起動競合'),
    ('driver', False, 'driver mismatch'),
])
def test_change_during_query(service, key, value, reason):
    service.during = lambda: setattr(service, key, value)
    with pytest.raises(ValueError, match=reason):
        launcher.preflight(True)
    assert service.destroyed and service.closed


def test_other_callers_keep_three_seconds(service):
    with pytest.raises(ValueError, match='応答なし'):
        site.params(service.node, 'roboteq_ros2_driver', ['wheel_circumference'])
    assert service.response_timeout == 3 and service.destroyed


def test_driver_replaced_during_query(service, monkeypatch):
    pids = iter([101, 102])
    monkeypatch.setattr(launcher, 'actual_driver', lambda *a: next(pids))
    with pytest.raises(ValueError, match='プロセス変更'):
        launcher.preflight(True)
    assert service.destroyed and service.closed
