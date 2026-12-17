"""CrazySim's Gazebo plugin polls its queues without sleeping: several CPU cores at 100 %.

Sleep 100 us per round instead (the IMU arrives every 1000 us), so laptops keep real time.
"""

import pathlib
import sys

SLEEP = 'std::this_thread::sleep_for(std::chrono::microseconds(100));'

path = pathlib.Path(sys.argv[1])
source = path.read_text()
for old, new in (
    ('if (!socketInit)\n\t\t\tcontinue;', f'if (!socketInit) {{ {SLEEP} continue; }}'),
    (
        'if(!socketInit || !cfLibAddrInitialized_)\n\t\t\tcontinue;',
        f'if(!socketInit || !cfLibAddrInitialized_) {{ {SLEEP} continue; }}',
    ),
    ('if(!socketInit)\n\t\t\tcontinue;', f'{SLEEP}\n\t\tif(!socketInit)\n\t\t\tcontinue;'),
):
    if source.count(old) != 1:
        sys.exit(f'{path}: expected exactly one {old!r}')
    source = source.replace(old, new)
path.write_text(source)
