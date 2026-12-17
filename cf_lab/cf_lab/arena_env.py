"""Prints the arena's network settings of config/arena.yaml as shell assignments for ./cf."""

import shlex

from cf_lab import setup_files


def cyclonedds_uri(interfaces):
    """Cyclone DDS uses one interface unless told otherwise; the mocap may be on another."""
    if not interfaces:
        return ''
    names = ''.join(f'<NetworkInterface name="{name}"/>' for name in interfaces)
    return (f'<CycloneDDS><Domain><General><Interfaces>{names}</Interfaces></General></Domain>'
            '</CycloneDDS>')


if __name__ == '__main__':
    arena = setup_files.load('/lab/config/arena.yaml')
    print(f'CF_DOMAIN={arena["ros_domain_id"]}')
    print(f'CF_CYCLONE={shlex.quote(cyclonedds_uri(arena["network_interfaces"]))}')
