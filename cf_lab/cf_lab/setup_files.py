"""Files the nodes read, generated from config/ for one flight: one source per number."""

import pathlib

import jinja2
import numpy as np
import yaml

from cf_lab.api import Vehicle

SIM = pathlib.Path('/opt/cf_lab/sim')
ROTOR_MASS = 0.0008  # [kg] of the simulated model
ROTOR_HEIGHT = 0.021  # [m]
# CrazySim's plugin turns a PWM into the rotor speed of pwm / 65535 * 0.18 N at this motor constant
PLUGIN_THRUST, PLUGIN_MOTOR_CONSTANT = 0.18, 2.3375e-8


def load(path):
    return yaml.safe_load(pathlib.Path(path).read_text())


def _write_parameters(path, parameters):
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}, sort_keys=False))


def simulated_model(vehicle, profile):
    """SDF of the Crazyflie with the vehicle's mass, inertia and thrust."""
    mass = vehicle.mass * profile['mass_factor']
    arm2, height2 = vehicle.arm_length**2, ROTOR_HEIGHT**2
    rotors = 4 * ROTOR_MASS * np.array([arm2 + height2, arm2 + height2, 2 * arm2])
    template = jinja2.Template(
        (SIM / 'crazyflie.sdf.jinja').read_text(), undefined=jinja2.StrictUndefined)
    return template.render(
        cf_id=0, cf_name='cf', cffirm_udp_port=19950, cflib_udp_port=19860,
        body_mass=mass - 4 * ROTOR_MASS,
        body_inertia=(vehicle.inertia - rotors).tolist(),
        rotor_mass=ROTOR_MASS, arm=vehicle.arm_length,
        motor_time_constant=profile['motor_time_constant'],
        motor_constant=vehicle.max_motor_thrust * PLUGIN_MOTOR_CONSTANT / PLUGIN_THRUST,
        moment_constant=vehicle.torque_coefficient)


def write(config, run, uri, initial_position):
    """Write the parameter files of the server, the marker assignment and the bridge."""
    position = [float(v) for v in initial_position]

    server = load(config / 'server.yaml')
    server['robots']['cf_1'].update(uri=uri, initial_position=position)
    server['all']['firmware_params']['ctrlMel']['mass'] = Vehicle.load(config / 'vehicle.yaml').mass
    _write_parameters(run / 'server.yaml', server)

    _write_parameters(run / 'offset_marker.yaml', {
        'drone_names': ['cf_1'], 'initial_positions': position, 'use_firmware_orientation': True,
        'max_initial_distance': 0.5, 'cf_1': {'marker_offset': [0.0, 0.0, 0.025]}})

    bridge = load(config / 'bridge.yaml')['/**']['ros__parameters']
    bridge['geofence'] = load(config / 'limits.yaml')['geofence']
    _write_parameters(run / 'bridge.yaml', bridge)
