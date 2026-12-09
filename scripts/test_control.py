"""Run the actual portable C++ firmware tests locally or over existing SSH."""
import argparse
import base64
import json
from pathlib import Path
import subprocess

RUNNER = '''
import json, pathlib, subprocess, tempfile
files=json.loads(__FILES__)
with tempfile.TemporaryDirectory(prefix='car-control-tests-') as work:
    root=pathlib.Path(work)
    for name, content in files.items(): (root/name).write_text(content,encoding='utf-8')
    for name in ('test_gimbal.cpp','test_drive.cpp'):
        exe=str(root/(name+'.out'))
        flags=['-fsanitize=address,undefined','-g'] if __SANITIZE__ else []
        subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic',*flags,'-I',work,str(root/name),'-o',exe],check=True)
        subprocess.run([exe],check=True)
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ssh-host')
    parser.add_argument('--identity-file')
    parser.add_argument('--sanitize', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    paths = ['firmware/control/include/gimbal.h', 'firmware/control/include/drive.h',
             'firmware/control/include/link_policy.h',
             'firmware/control/include/bench_protocol.h', 'firmware/shared/control_protocol.h',
             'tests/firmware/test_gimbal.cpp', 'tests/firmware/test_drive.cpp']
    files = {Path(path).name: (root / path).read_text(encoding='utf-8-sig') for path in paths}
    code = RUNNER.replace('__FILES__', repr(json.dumps(files))).replace('__SANITIZE__', repr(args.sanitize))
    if args.ssh_host:
        command = ['ssh', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8']
        if args.identity_file:
            command += ['-i', args.identity_file, '-o', 'IdentitiesOnly=yes']
        command += [args.ssh_host, 'python3 -']
        encoded = base64.b64encode(code.encode()).decode()
        subprocess.run(command, input=f'import base64; exec(base64.b64decode({encoded!r}))', text=True, check=True)
    else:
        exec(compile(code, '<native-control-tests>', 'exec'))


if __name__ == '__main__':
    main()
