"""config/sensors_*.parm: every line is a parameter SITL has, and harsh is never milder than mild."""
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[1] / 'config'

# Names checked against ArduPilot's libraries/SITL/SITL.cpp and SITL_Baro.cpp. A name SITL
# does not know is ignored at start-up without stopping it, so a typing error would
# quietly leave a sensor ideal.
KNOWN = ({f'SIM_{kind}{n}_RND' for kind in ('ACC', 'GYR') for n in (1, 2)}
         | {f'SIM_{kind}{n}_BIAS_{axis}' for kind in ('ACC', 'GYR') for n in (1, 2) for axis in 'XYZ'}
         | {'SIM_VIB_MOT_MASK', 'SIM_VIB_FREQ_X', 'SIM_VIB_FREQ_Y', 'SIM_VIB_FREQ_Z'}
         | {'SIM_BARO_RND', 'SIM_BAR2_RND', 'SIM_BARO_DRIFT', 'SIM_BAR2_DRIFT', 'SIM_SONAR_RND', 'SIM_FLOW_RND'})


def read(level):
    values = {}
    for line in (CONFIG / f'sensors_{level}.parm').read_text().splitlines():
        if line.strip() and not line.startswith('#'):
            name, value = line.split()
            assert name not in values, name
            values[name] = float(value)
    return values


def test_only_known_parameters_and_all_of_them():
    for level in ('mild', 'harsh'):
        assert set(read(level)) == KNOWN


def test_harsh_is_worse_than_mild_in_every_line():
    mild, harsh = read('mild'), read('harsh')
    for name in KNOWN:
        if name.startswith('SIM_VIB_'):          # which motors, and how fast they turn: the same in both
            assert harsh[name] == mild[name] > 0
            continue
        assert abs(harsh[name]) > abs(mild[name]), name
        assert harsh[name] * mild[name] > 0, name


def test_the_two_inertial_sensors_disagree_by_less_than_the_autopilot_tolerates():
    # ArduPilot refuses to arm when its accelerometers differ by 0.75 m/s^2 or its gyros by 5 deg/s.
    harsh = read('harsh')
    for axis in 'XYZ':
        assert abs(harsh[f'SIM_ACC1_BIAS_{axis}'] - harsh[f'SIM_ACC2_BIAS_{axis}']) < 0.5
        assert abs(harsh[f'SIM_GYR1_BIAS_{axis}'] - harsh[f'SIM_GYR2_BIAS_{axis}']) < 0.05


def test_vibration_is_switched_on():
    # Without the mask SITL never counts the motors as running, and without a frequency
    # the accelerometer vibration value is not used: both were missing at first.
    for level in ('mild', 'harsh'):
        values = read(level)
        assert values['SIM_VIB_MOT_MASK'] == 15
        assert all(values[f'SIM_VIB_FREQ_{axis}'] > 0 for axis in 'XYZ')
