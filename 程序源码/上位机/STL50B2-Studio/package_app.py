"""Build a self-contained source ZIP from an explicit allowlist."""
import argparse
import hashlib
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parent
FILES = ('app.py', 'source.py', 'radar.py', 'import_sample.py', 'package_app.py',
         'slam.py', 'controller.py', 'autonomy.py', 'tests/test_autonomy.py',
         'web/autonomy.js', 'web/autonomy.css', '闭环导航.md',
         'planner.py', 'tests/test_planner.py', 'web/navigation.js', 'web/navigation.css',
         '自动寻路算法.md',
         'Start.cmd', 'run.sh', 'README.md', 'source.example.json',
         'web/index.html', 'web/app.js', 'web/style.css', 'web/mark.svg',
         'tests/__init__.py', 'tests/test_app.py', 'tests/mock_stream.py',
         'tests/sanitized-state-event.json',
         'duplex.py','mapstore.py','posegraph.py','virtual_board.py',
         'mission.py','predictive.py','fusion.py','incremental.py','calibrate.py','verify_virtual.py',
         'tests/test_advanced.py','tests/calibration-example.csv','进阶算法与标定.md',
         'esp32/main/bridge.c','esp32/main/link.h','esp32/main/CMakeLists.txt','esp32/CMakeLists.txt',
         'esp32/sdkconfig.defaults','esp32/pair.py','esp32/LICENSE',
         'Start-Board.cmd','Start-Board-BT.cmd','Start-Virtual.cmd','Relay.cmd','B-Relay.ps1',
         'serialrelay.py','bt_link.py','tests/test_link.py',
         'BalanceLink.md','tests/test_mapping.py','tests/test_duplex.py','tests/lc_test.c',
         'nav_ai.py','models/nav_supervisor.json','tools/train_nav_supervisor.py',
         'tests/test_supervisor.py',
         'stm32/build-gcc.ps1','stm32/Project.uvprojx','stm32/LICENSE')


def build(configured):
    files = FILES + (('source.json',) if configured else ())
    files += tuple(p.relative_to(ROOT).as_posix()
                   for folder in ('Hardware','Library','Start','System','User')
                   for p in sorted((ROOT/'stm32'/folder).rglob('*'))
                   if p.suffix.lower() in ('.h','.c','.s','.ld') and 'private' not in p.name.lower())
    name = 'STL50B2-Studio-WSL2' if configured else 'STL50B2-Studio-Clean'
    path = ROOT/'dist'/(name+'.zip')
    path.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(path, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('00-先读我.md',(ROOT/'00-先读我.md').read_bytes())
        for file in files:
            payload = (ROOT/file).read_bytes().replace(b'\r\n', b'\n')
            if file.endswith(('.cmd','.ps1')):
                payload = payload.replace(b'\n', b'\r\n')
            archive.writestr('STL50B2-Studio/'+file, payload)
    with zipfile.ZipFile(path) as archive:
        assert archive.testzip() is None
    print(path.name, hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--configured', action='store_true', help='Include your private source.json')
    build(parser.parse_args().configured)
