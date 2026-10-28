import ctypes
import math

from pendularm import integration
from pendularm.lib.errors import Rejected

INTEGRAL_LIMIT = 100.0
DEFAULT_KP = 200.0
DEFAULT_KI = 300.0
DEFAULT_KD = 40.0
MAX_STEPS_PER_RUN = 5000
PIVOT_EPSILON = 1e-12
FD_STEP = 1e-6


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def signum(value):
    if value != value:
        return math.nan
    return math.copysign(1.0, value)


def _positive_finite(values):
    return all(math.isfinite(value) and value > 0.0 for value in values)


def _non_negative_finite(values):
    return all(math.isfinite(value) and value >= 0.0 for value in values)


class Parameters:
    def __init__(self, links):
        if links not in (2, 3):
            raise ValueError("arm must have two or three links")
        self.gravity = 9.81
        self.masses = [1.0] * links
        self.lengths = [1.0] * links

    def __repr__(self):
        return "Parameters(gravity={}, masses={}, lengths={})".format(
            self.gravity, self.masses, self.lengths
        )


class Pid:
    def __init__(self, links):
        self.enabled = False
        self.kp = [DEFAULT_KP] * links
        self.ki = [DEFAULT_KI] * links
        self.kd = [DEFAULT_KD] * links
        self.integral = [0.0] * links

    def __repr__(self):
        return "Pid(enabled={}, kp={}, ki={}, kd={}, integral={})".format(
            self.enabled, self.kp, self.ki, self.kd, self.integral
        )

    def reset(self):
        self.integral = [0.0] * len(self.integral)

    def set_enabled(self, enabled):
        if enabled and not self.enabled:
            self.reset()
        self.enabled = enabled

    def effort(self, setpoint, setpoint_velocity, position, velocity, limits, dt):
        if not self.enabled:
            return [0.0] * len(position)
        return [
            self._joint_effort(
                joint, setpoint, setpoint_velocity, position, velocity, limits, dt
            )
            for joint in range(len(position))
        ]

    def _joint_effort(
        self, joint, setpoint, setpoint_velocity, position, velocity, limits, dt
    ):
        position_error = setpoint[joint] - position[joint]
        previous = self.integral[joint]
        self.integral[joint] = clamp(
            previous + position_error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT
        )

        def output(integral):
            return (
                self.kp[joint] * position_error
                + self.ki[joint] * integral
                + self.kd[joint] * (setpoint_velocity[joint] - velocity[joint])
            )

        limit = limits[joint] if joint < len(limits) else None
        if limit is None:
            return output(self.integral[joint])
        raw = output(self.integral[joint])
        if abs(raw) > limit and signum(raw) == signum(position_error):
            self.integral[joint] = previous
        return clamp(output(self.integral[joint]), -limit, limit)


class Arm:
    def __init__(self, links):
        self.params = Parameters(links)
        self.position = [0.0] * links
        self.velocity = [0.0] * links
        self.effort = [0.0] * links
        self.setpoint = [0.0] * links
        self.setpoint_velocity = [0.0] * links
        self.pid = Pid(links)
        self.paused = False
        self.time = 0.0
        self.timestep = 0.001
        self.integrator = "rk4"
        self.effort_limit = [None] * links
        self.unsimulated = 0.0

    def __repr__(self):
        return "Arm(time={:.3f}, position={}, velocity={}, setpoint={}, paused={}, integrator={}, timestep={})".format(
            self.time,
            self.position,
            self.velocity,
            self.setpoint,
            self.paused,
            self.integrator,
            self.timestep,
        )

    def links(self):
        return len(self.position)

    def reset(self):
        links = self.links()
        self.position = [0.0] * links
        self.velocity = [0.0] * links
        self.effort = [0.0] * links
        self.setpoint = [0.0] * links
        self.setpoint_velocity = [0.0] * links
        self.pid.reset()
        self.time = 0.0
        self.unsimulated = 0.0

    def _per_joint(self, values, valid):
        return values is None or (len(values) == self.links() and valid(values))

    def set_gains(self, kp=None, ki=None, kd=None):
        valid = [self._per_joint(gains, _non_negative_finite) for gains in (kp, ki, kd)]
        if valid[0] and kp is not None:
            self.pid.kp = list(kp)
        if valid[1] and ki is not None:
            self.pid.ki = list(ki)
        if valid[2] and kd is not None:
            self.pid.kd = list(kd)
        for name, is_valid in zip(("kp", "ki", "kd"), valid):
            if not is_valid:
                raise Rejected(
                    "{} must be a non-negative array with one value per joint".format(
                        name
                    )
                )

    def set_parameters(self, gravity=None, masses=None, lengths=None):
        valid_gravity = gravity is None or (math.isfinite(gravity) and gravity >= 0.0)
        valid_masses = self._per_joint(masses, _positive_finite)
        valid_lengths = self._per_joint(lengths, _positive_finite)
        if valid_gravity and gravity is not None:
            self.params.gravity = gravity
        if valid_masses and masses is not None:
            self.params.masses = list(masses)
        if valid_lengths and lengths is not None:
            self.params.lengths = list(lengths)
        if not valid_gravity:
            raise Rejected("gravity must be non-negative")
        if not valid_masses:
            raise Rejected("masses must be positive arrays with one value per joint")
        if not valid_lengths:
            raise Rejected("lengths must be positive arrays with one value per joint")

    def set_integrator(self, method=None, timestep=None):
        valid_method = (
            method is None or integration.parse_integrator(method) is not None
        )
        valid_timestep = timestep is None or (
            math.isfinite(timestep) and timestep > 0.0
        )
        if valid_method and method is not None:
            self.integrator = method
        if valid_timestep and timestep is not None:
            self.timestep = timestep
        if not valid_method:
            raise Rejected("unknown integrator method")
        if not valid_timestep:
            raise Rejected("timestep must be positive")

    def apply_impulse(self, fx, fy):
        if not math.isfinite(fx) or not math.isfinite(fy):
            raise Rejected("'fx' and 'fy' must be finite numbers")
        jacobian = end_effector_jacobian(self.params, self.position)
        torque = [dx * fx + dy * fy for dx, dy in jacobian]
        kick = solve(mass_matrix(self.params, self.position), torque)
        if kick is None:
            raise Rejected("singular mass matrix at the current pose")
        self.velocity = [v + dv for v, dv in zip(self.velocity, kick)]

    def set_effort_limit(self, limits):
        valid = len(limits) == self.links() and all(
            limit is None or (math.isfinite(limit) and limit > 0.0) for limit in limits
        )
        if not valid:
            raise Rejected(
                "max_effort must have one positive value (or null for unlimited) per joint"
            )
        self.effort_limit = list(limits)

    def set_setpoint(self, position, velocity=()):
        if len(position) != self.links():
            raise Rejected("setpoint position has wrong length")
        self.setpoint = list(position)
        if len(velocity) == self.links():
            self.setpoint_velocity = list(velocity)
        else:
            self.setpoint_velocity = [0.0] * self.links()

    def run_for(self, wall_seconds):
        if self.paused:
            self.unsimulated = 0.0
            return
        self.unsimulated += wall_seconds
        steps = 0
        while self.unsimulated >= self.timestep and steps < MAX_STEPS_PER_RUN:
            self.advance()
            self.unsimulated -= self.timestep
            steps += 1
        if steps == MAX_STEPS_PER_RUN:
            self.unsimulated = 0.0

    def advance(self):
        if self.paused:
            return
        dt = self.timestep
        self.effort = self.pid.effort(
            self.setpoint,
            self.setpoint_velocity,
            self.position,
            self.velocity,
            self.effort_limit,
            dt,
        )
        params = self.params
        effort = list(self.effort)
        self.position, self.velocity = integration.step_n(
            self.integrator,
            self.time,
            self.position,
            self.velocity,
            dt,
            lambda t, q, qdot: acceleration(params, q, qdot, effort, t),
        )
        self.time += dt


def absolute_angles(q):
    angles = []
    running = 0.0
    for angle in q:
        running += angle
        angles.append(running)
    return angles


def _load_libm_hypot():
    try:
        function = ctypes.CDLL(None).hypot
    except (AttributeError, OSError):
        return math.hypot
    function.restype = ctypes.c_double
    function.argtypes = [ctypes.c_double, ctypes.c_double]
    return function


hypot = _load_libm_hypot()


def sin(angle):
    return math.sin(angle) if math.isfinite(angle) else math.nan


def cos(angle):
    return math.cos(angle) if math.isfinite(angle) else math.nan


def sincos(angle):
    if math.isfinite(angle):
        return math.sin(angle), math.cos(angle)
    return math.nan, math.nan


def rust_sum(values):
    total = -0.0
    for value in values:
        total += value
    return total


def _segment_scale(lengths, segment, link):
    return 0.5 * lengths[segment] if segment == link else lengths[segment]


def _accumulate_links(params, rotations, first, mass, full_x, full_y, snapshots=None):
    lengths = params.lengths
    masses = params.masses
    for link in range(first, len(rotations)):
        if snapshots is not None:
            snapshots.append(([list(row) for row in mass], full_x, full_y))
        sine, cosine = rotations[link]
        half = 0.5 * lengths[link]
        whole = lengths[link]
        xs = [x - half * sine for x in full_x] + [0.0 - half * sine]
        ys = [y + half * cosine for y in full_y] + [0.0 + half * cosine]
        full_x = [x - whole * sine for x in full_x] + [0.0 - whole * sine]
        full_y = [y + whole * cosine for y in full_y] + [0.0 + whole * cosine]
        m = masses[link]
        inertia = m * lengths[link] * lengths[link] / 12.0
        for row in range(link + 1):
            mass_row = mass[row]
            x_row = xs[row]
            y_row = ys[row]
            for col in range(link + 1):
                mass_row[col] += m * (x_row * xs[col] + y_row * ys[col]) + inertia
    return mass


def _mass_with_snapshots(params, q):
    n = len(q)
    rotations = [sincos(angle) for angle in absolute_angles(q)]
    snapshots = []
    mass = _accumulate_links(
        params, rotations, 0, [[0.0] * n for _ in range(n)], [], [], snapshots
    )
    return mass, rotations, snapshots


def mass_matrix(params, q):
    n = len(q)
    rotations = [sincos(angle) for angle in absolute_angles(q)]
    return _accumulate_links(
        params, rotations, 0, [[0.0] * n for _ in range(n)], [], []
    )


def gravity_load(params, q):
    n = len(q)
    lengths = params.lengths
    cosines = [cos(angle) for angle in absolute_angles(q)]
    loads = []
    for joint in range(n):
        total = -0.0
        partial = -0.0
        for link in range(joint, n):
            arm_sum = partial + 0.5 * lengths[link] * cosines[link]
            partial = partial + lengths[link] * cosines[link]
            total += params.masses[link] * params.gravity * arm_sum
        loads.append(total)
    return loads


def _perturbed_mass(params, q, axis, offset, rotations, snapshots):
    shifted = list(q)
    shifted[axis] += offset
    moved = rotations[:axis] + [
        sincos(angle) for angle in absolute_angles(shifted)[axis:]
    ]
    mass, full_x, full_y = snapshots[axis]
    return _accumulate_links(
        params, moved, axis, [list(row) for row in mass], full_x, full_y
    )


def _coriolis_from(params, q, qdot, rotations, snapshots):
    n = len(q)
    scale = 2.0 * FD_STEP
    derivative = []
    for axis in range(n):
        upper = _perturbed_mass(params, q, axis, FD_STEP, rotations, snapshots)
        lower = _perturbed_mass(params, q, axis, -FD_STEP, rotations, snapshots)
        derivative.append(
            [
                [(upper[row][col] - lower[row][col]) / scale for col in range(n)]
                for row in range(n)
            ]
        )
    result = [0.0] * n
    for i in range(n):
        total = 0.0
        for j in range(n):
            for k in range(n):
                christoffel = 0.5 * (
                    derivative[k][i][j] + derivative[j][i][k] - derivative[i][j][k]
                )
                total += christoffel * qdot[j] * qdot[k]
        result[i] = total
    return result


def coriolis(params, q, qdot):
    _, rotations, snapshots = _mass_with_snapshots(params, q)
    return _coriolis_from(params, q, qdot, rotations, snapshots)


def acceleration(params, q, qdot, effort, time=0.0):
    mass, rotations, snapshots = _mass_with_snapshots(params, q)
    velocity_terms = _coriolis_from(params, q, qdot, rotations, snapshots)
    gravity = gravity_load(params, q)
    rhs = [effort[i] - velocity_terms[i] - gravity[i] for i in range(len(q))]
    solution = solve(mass, rhs)
    return solution if solution is not None else [0.0] * len(q)


def end_effector_jacobian(params, q):
    phi = absolute_angles(q)
    n = len(q)
    columns = []
    for joint in range(n):
        dx = dy = 0.0
        for segment in range(joint, n):
            sine, cosine = sincos(phi[segment])
            dx = dx - params.lengths[segment] * sine
            dy = dy + params.lengths[segment] * cosine
        columns.append((dx, dy))
    return columns


def _magnitude_order(value):
    return (1, 0.0) if value != value else (0, value)


def pivot_row(a, column):
    best = column
    for row in range(column + 1, len(a)):
        if _magnitude_order(abs(a[row][column])) >= _magnitude_order(
            abs(a[best][column])
        ):
            best = row
    return best


def solve(matrix, rhs):
    a = [list(row) for row in matrix]
    b = list(rhs)
    n = len(b)
    for column in range(n):
        pivot = pivot_row(a, column)
        if not abs(a[pivot][column]) >= PIVOT_EPSILON:
            return None
        a[column], a[pivot] = a[pivot], a[column]
        b[column], b[pivot] = b[pivot], b[column]
        scale = a[column][column]
        for j in range(column, n):
            a[column][j] /= scale
        b[column] /= scale
        for row in range(n):
            if row != column:
                factor = a[row][column]
                for j in range(column, n):
                    a[row][j] -= factor * a[column][j]
                b[row] -= factor * b[column]
    return b
