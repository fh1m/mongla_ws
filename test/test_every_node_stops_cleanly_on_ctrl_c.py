"""Every node that spins treats Jazzy's Ctrl-C as a stop.

On Jazzy, SIGINT shuts the context down and the executor raises
`ExternalShutdownException` out of `spin()`. A main that catches only
KeyboardInterrupt exits 1 with a traceback, and the vision launch then
reports the process as died and RESTARTS it: on Kutum a normal Ctrl-C left
the detector process running past 30 s. The shared
`mongla_runtime.spin` handles it, and since #533 (the RCLError form of the
same Ctrl-C) it is the only module allowed to spin an executor: every other
main calls `spin()` or `spin_executor()`, which know every form.
"""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1] / 'src'
OWN_SPIN = re.compile(r'^\s*(?:ex|executor)\.spin\(\)', re.M)


def test_a_module_spinning_its_own_executor_handles_the_shutdown():
    spinners, missing = [], []
    for py in ROOT.glob('*/*/**/*.py'):
        if '/test/' in str(py):
            continue
        src = py.read_text()
        if OWN_SPIN.search(src):
            spinners.append(py.name)
            if 'ExternalShutdownException' not in src:
                missing.append(str(py.relative_to(ROOT)))
    assert spinners == ['spin.py'], (
        f'{spinners}: only mongla_runtime/spin.py may call executor.spin(); '
        f'use mongla_runtime.spin.spin_executor')
    assert not missing, (
        f'{missing} spin an executor and do not catch '
        f'ExternalShutdownException: on Jazzy a Ctrl-C exits 1 and the launch '
        f'restarts the process')
