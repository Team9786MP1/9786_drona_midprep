"""Minimal in-process stand-in for rclpy and the message packages (test only).

Messages are generated from the real .msg/.srv text and enforce the same field
names and Python types that rclpy asserts, so a wrong field or an int assigned
to a float field fails here as it would on a real system.
"""
import copy
import sys
import types
from pathlib import Path

PRIMITIVES = {'bool': bool, 'byte': int, 'char': int, 'string': str,
              'float32': float, 'float64': float,
              **{f'{u}int{n}': int for u in ('', 'u') for n in (8, 16, 32, 64)}}
REGISTRY = {}


class Message:
    __slots__ = ()
    _fields = ()

    def __init__(self, **kwargs):
        for name, ftype in self._fields:
            object.__setattr__(self, name, _default(ftype, self._pkg))
        for key, value in kwargs.items():
            setattr(self, key, value)

    def __setattr__(self, name, value):
        ftype = dict(self._fields).get(name)
        if ftype is None:
            raise AttributeError(f'{type(self).__name__} has no field {name!r}')
        _check(ftype, value, self._pkg, f'{type(self).__name__}.{name}')
        object.__setattr__(self, name, value)

    @classmethod
    def get_fields_and_field_types(cls):
        return dict(cls._fields)

    def __repr__(self):
        return f'{type(self).__name__}(' + ', '.join(f'{n}={getattr(self, n)!r}' for n, _ in self._fields) + ')'


def _resolve(base, pkg):
    if base in PRIMITIVES:
        return PRIMITIVES[base]
    key = base if '/' in base else f'{pkg}/{base}'
    return REGISTRY[key]


def _split(ftype):
    if ftype.endswith(']'):
        base, size = ftype[:-1].split('[')
        return base, (int(size.lstrip('<=')) if size and not size.startswith('<=') else None), True
    return ftype, None, False


def _default(ftype, pkg):
    base, size, is_array = _split(ftype)
    kind = _resolve(base, pkg)
    if is_array:
        return [kind() for _ in range(size)] if size else []
    return kind()


def _check(ftype, value, pkg, where):
    base, size, is_array = _split(ftype)
    kind = _resolve(base, pkg)

    def one(v):
        if kind is float:
            ok = isinstance(v, float)
        elif kind is int:
            ok = isinstance(v, int) and not isinstance(v, bool)
        elif kind is bool:
            ok = isinstance(v, bool)
        else:
            ok = isinstance(v, kind)
        if not ok:
            raise AssertionError(f'{where}: expected {kind.__name__}, got {type(v).__name__} ({v!r})')
    if is_array:
        if base == 'uint8' and isinstance(value, (bytes, bytearray)):
            return
        if isinstance(value, (str, bytes)) or not hasattr(value, '__iter__'):
            raise AssertionError(f'{where}: expected a sequence')
        if hasattr(value, 'dtype'):
            return
        for v in value:
            one(v)
        if size is not None and len(value) != size:
            raise AssertionError(f'{where}: expected {size} elements')
    else:
        one(value)


def define(pkg, name, spec):
    fields = []
    for line in spec.splitlines():
        line = line.split('#')[0].strip()
        if line:
            ftype, fname = line.split()[:2]
            fields.append((fname.split('=')[0], ftype))
    cls = type(name, (Message,), {'__slots__': tuple(f for f, _ in fields), '_fields': tuple(fields), '_pkg': pkg})
    REGISTRY[f'{pkg}/{name}'] = cls
    return cls


def module(name):
    if name not in sys.modules:
        mod = types.ModuleType(name)
        sys.modules[name] = mod
        if '.' in name:
            parent, child = name.rsplit('.', 1)
            setattr(module(parent), child, mod)
    return sys.modules[name]


def add_msg(pkg, name, spec):
    setattr(module(f'{pkg}.msg'), name, define(pkg, name, spec))


def add_srv(pkg, name, spec):
    request, _, response = spec.partition('---')
    srv = type(name, (), {'Request': define(pkg, name + '_Request', request),
                          'Response': define(pkg, name + '_Response', response)})
    setattr(module(f'{pkg}.srv'), name, srv)


XYZ = 'float64 x\nfloat64 y\nfloat64 z'
add_msg('builtin_interfaces', 'Time', 'int32 sec\nuint32 nanosec')
add_msg('std_msgs', 'Header', 'builtin_interfaces/Time stamp\nstring frame_id')
add_msg('std_msgs', 'String', 'string data')
add_msg('std_msgs', 'Bool', 'bool data')
add_msg('geometry_msgs', 'Point', XYZ)
add_msg('geometry_msgs', 'Vector3', XYZ)
add_msg('geometry_msgs', 'Quaternion', XYZ + '\nfloat64 w')
add_msg('geometry_msgs', 'Pose', 'Point position\nQuaternion orientation')
add_msg('geometry_msgs', 'PoseWithCovariance', 'Pose pose\nfloat64[36] covariance')
add_msg('geometry_msgs', 'Twist', 'Vector3 linear\nVector3 angular')
add_msg('geometry_msgs', 'TwistWithCovariance', 'Twist twist\nfloat64[36] covariance')
add_msg('nav_msgs', 'Odometry', 'std_msgs/Header header\nstring child_frame_id\n'
        'geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist')
add_msg('sensor_msgs', 'Imu', 'std_msgs/Header header\ngeometry_msgs/Quaternion orientation\n'
        'float64[9] orientation_covariance\ngeometry_msgs/Vector3 angular_velocity\n'
        'float64[9] angular_velocity_covariance\ngeometry_msgs/Vector3 linear_acceleration\n'
        'float64[9] linear_acceleration_covariance')
add_msg('sensor_msgs', 'Image', 'std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\n'
        'uint8 is_bigendian\nuint32 step\nuint8[] data')
add_msg('sensor_msgs', 'CameraInfo', 'std_msgs/Header header\nuint32 height\nuint32 width\n'
        'string distortion_model\nfloat64[] d\nfloat64[9] k\nfloat64[9] r\nfloat64[12] p')
add_msg('sensor_msgs', 'FluidPressure', 'std_msgs/Header header\nfloat64 fluid_pressure\nfloat64 variance')
add_msg('rcl_interfaces', 'SetParametersResult', 'bool successful\nstring reason')
add_srv('std_srvs', 'Trigger', '---\nbool success\nstring message')
add_srv('std_srvs', 'SetBool', 'bool data\n---\nbool success\nstring message')


class ParameterDescriptor:
    def __init__(self, dynamic_typing=False, **_):
        self.dynamic_typing = dynamic_typing


module('rcl_interfaces.msg').ParameterDescriptor = ParameterDescriptor


def load_interfaces(pkg, folder):
    """Dependency order is resolved by retrying until every file parses."""
    pending = sorted(Path(folder).glob('msg/*.msg')) + sorted(Path(folder).glob('srv/*.srv'))
    for _ in range(len(pending) + 1):
        failed = []
        for path in pending:
            try:
                (add_msg if path.suffix == '.msg' else add_srv)(pkg, path.stem, path.read_text())
                # touching defaults proves every nested type exists
                target = REGISTRY.get(f'{pkg}/{path.stem}') or REGISTRY[f'{pkg}/{path.stem}_Request']
                target()
            except KeyError:
                failed.append(path)
        pending = failed
        if not pending:
            return
    raise RuntimeError(f'unresolved interface types: {pending}')


# ------------------------------------------------------------------ rclpy
class Context:
    def __init__(self):
        self.reset()

    def reset(self):
        self.ns = 1_000_000_000_000      # integer nanoseconds, like ROS time
        self.nodes = []
        self.timers = []
        self.subs = {}
        self.pubs = {}
        self.services = {}
        self.params = {}
        self.strict_params = True
        self.ok = True

    @property
    def t(self):
        return self.ns * 1e-9

    def run(self, seconds, step_ns=1_000_000):
        end = self.ns + int(round(seconds * 1e9))
        while self.ns < end:
            self.ns += step_ns
            for timer in list(self.timers):
                while timer.active and timer.next_ns <= self.ns:
                    timer.next_ns += timer.period_ns
                    timer.callback()


CTX = Context()


class TimeObj:
    def __init__(self, seconds=0, nanoseconds=0):
        self.nanoseconds = int(seconds * 1e9) + int(nanoseconds)

    def to_msg(self):
        return REGISTRY['builtin_interfaces/Time'](sec=self.nanoseconds // 10**9,
                                                   nanosec=self.nanoseconds % 10**9)

    @classmethod
    def from_msg(cls, msg):
        return cls(nanoseconds=msg.sec * 10**9 + msg.nanosec)


class Clock:
    def now(self):
        return TimeObj(nanoseconds=CTX.ns)


class Logger:
    def __init__(self, name):
        self.name, self.lines = name, []

    def _log(self, level, text):
        self.lines.append((CTX.t, level, text))
        if Logger.echo:
            print(f'    [{CTX.t - 1000:8.3f}] [{self.name}] {level}: {text}')

    def info(self, text, **_): self._log('INFO', text)
    def warn(self, text, **_): self._log('WARN', text)
    warning = warn
    def error(self, text, **_): self._log('ERROR', text)
    def debug(self, text, **_): pass


Logger.echo = True


class Timer:
    def __init__(self, period, callback):
        self.period_ns = max(1, int(round(period * 1e9)))
        self.next_ns = CTX.ns + self.period_ns
        self.callback, self.active = callback, True

    def cancel(self): self.active = False


class Publisher:
    def __init__(self, kind, topic, node):
        self.kind, self.topic, self.node, self.count = kind, topic, node, 0

    def publish(self, msg):
        assert isinstance(msg, self.kind), f'{self.topic}: published {type(msg).__name__}, expected {self.kind.__name__}'
        self.count += 1
        for kind, callback in list(CTX.subs.get(self.topic, [])):
            assert kind is self.kind, f'{self.topic}: type mismatch {kind.__name__} vs {self.kind.__name__}'
            callback(copy.deepcopy(msg))

    def get_subscription_count(self):
        return len(CTX.subs.get(self.topic, []))


class Parameter:
    def __init__(self, value): self.value = value


class Node:
    def __init__(self, name, **_):
        self._name = name
        self._params = {}
        self._logger = Logger(name)
        self._timers = []
        self._subs = []
        self._param_callbacks = []
        CTX.nodes.append(self)

    def get_name(self): return self._name
    def get_logger(self): return self._logger
    def get_clock(self): return Clock()

    def declare_parameter(self, name, value=None, descriptor=None, **_):
        overrides = CTX.params.get(self._name, {})
        if name in overrides:
            given = overrides[name]
            dynamic = descriptor is not None and getattr(descriptor, 'dynamic_typing', False)
            if CTX.strict_params and not dynamic and value is not None:
                same = (type(given) is type(value)) or (isinstance(value, (list, tuple)) and isinstance(given, (list, tuple)))
                assert same, f'{self._name}.{name}: override {given!r} has a different type from default {value!r}'
            value = given
        self._params[name] = value
        return Parameter(value)

    def get_parameter(self, name):
        return Parameter(self._params[name])

    def add_on_set_parameters_callback(self, callback):
        self._param_callbacks.append(callback)

    def create_publisher(self, kind, topic, qos=10, **_):
        pub = Publisher(kind, topic, self)
        CTX.pubs.setdefault(topic, []).append(pub)
        return pub

    def create_subscription(self, kind, topic, callback, qos=10, **_):
        entry = (kind, callback)
        CTX.subs.setdefault(topic, []).append(entry)
        self._subs.append((topic, entry))
        return entry

    def create_timer(self, period, callback, **_):
        timer = Timer(period, callback)
        CTX.timers.append(timer)
        self._timers.append(timer)
        return timer

    def create_service(self, kind, name, callback, **_):
        assert name not in CTX.services, f'service {name} already exists'
        CTX.services[name] = (kind, callback)
        return name

    def create_client(self, kind, name, **_):
        class Future:
            def done(self): return False

        class Client:
            def call_async(self, request): return Future()
            def wait_for_service(self, timeout_sec=None): return True
        return Client()

    def count_publishers(self, topic):
        return len(CTX.pubs.get(topic, []))

    def destroy_node(self):
        for timer in self._timers:
            timer.cancel()
        for topic, entry in self._subs:
            if entry in CTX.subs.get(topic, []):
                CTX.subs[topic].remove(entry)
        for topic, pubs in CTX.pubs.items():
            CTX.pubs[topic] = [p for p in pubs if p.node is not self]
        for name in [n for n, (_, cb) in CTX.services.items() if getattr(cb, '__self__', None) is self]:
            del CTX.services[name]


def call_service(name, **fields):
    kind, callback = CTX.services[name]
    return callback(kind.Request(**fields), kind.Response())


rclpy = module('rclpy')
rclpy.init = lambda *a, **k: None
rclpy.shutdown = rclpy.try_shutdown = lambda *a, **k: None
rclpy.ok = lambda: CTX.ok
rclpy.spin = lambda node: None
module('rclpy.node').Node = Node
module('rclpy.time').Time = TimeObj
qos = module('rclpy.qos')


class QoSProfile:
    def __init__(self, **kwargs): self.__dict__.update(kwargs)


class _Enum:
    BEST_EFFORT = RELIABLE = KEEP_LAST = VOLATILE = TRANSIENT_LOCAL = 0


qos.QoSProfile, qos.ReliabilityPolicy, qos.HistoryPolicy, qos.DurabilityPolicy = QoSProfile, _Enum, _Enum, _Enum
qos.qos_profile_sensor_data = QoSProfile()


class SignalHandlerOptions:
    NO = 0


class ExternalShutdownException(Exception):
    pass


module('rclpy.signals').SignalHandlerOptions = SignalHandlerOptions
module('rclpy.executors').ExternalShutdownException = ExternalShutdownException
