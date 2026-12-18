"""Our panels, served to Lichtblick as a workspace's extensions.

Lichtblick loads an extension from a server only when the build names an API
(`apiUrl`) and the link names a workspace. The release build names none, so
`api_bundle` sets it in the pinned bundle as it is served, and fails loudly,
not silently, when a new version no longer carries the one line it changes.

An extension is a `.foxe`: a zip of `package.json` and `dist/extension.js`.
Ours are plain JavaScript with no build step; `foxe` zips one directory of
`panels/` and puts the verb table above the code, read from
`mongla_control/commands.py` and the Move action, and the tunable settings
and cameras from `seat.py`, so a change there reaches the browser with no
edit here; then `panels/common.js`, the helpers every panel shares. The look
is not in a panel: it is `theme/batighor.css`, linked into Kutum's app page,
and carried as THEME_CSS for a page that does not link it (the desktop app).

Lichtblick keeps an extension in the browser and downloads it again only when
its version changes; the version is the content's hash, so every change is
seen and nothing unchanged is downloaded twice.
"""
from __future__ import annotations

import base64
import hashlib
import io
import json
import re
import zipfile
from pathlib import Path

WORKSPACE = 'mongla'
PUBLISHER = 'mongla'
QUALIFIED = f'{PUBLISHER}.batighor'      # every panel type is `mongla.batighor.<Name>`
API = '/api'

# The one switch in the release bundle (lichtblick 1.30.0, main.<hash>.js):
# its build-time config object. `version` makes the match exact to a release.
_API_OFF = re.compile(rb'apiUrl:void 0,(version:"[0-9.]+")')
_MAIN = re.compile(r'main\.[0-9a-f]{16,}\.js')


def verbs() -> dict:
    """Every verb the helm accepts: help, fields with their types, defaults."""
    from mongla_control.commands import COMMANDS
    from mongla_interfaces.action import Move

    types = Move.Goal.get_fields_and_field_types()
    # A verb naming a field the imported Move.Goal lacks means the generated
    # interfaces are older than the source: say so, not KeyError (#406).
    missing = sorted({f for row in COMMANDS.values() for f in row['fields']} - set(types))
    if missing:
        raise RuntimeError(
            f'the imported Move.Goal has no {", ".join(missing)}: the generated '
            'mongla_interfaces is older than its source. Rebuild it '
            '(colcon build --packages-select mongla_interfaces) and source '
            'install/setup.bash again.')
    return {name: {'help': row['help'],
                   'fields': {f: types[f] for f in row['fields']},
                   'defaults': row.get('defaults', {}),
                   'board': on_the_board(name)}
            for name, row in COMMANDS.items()}


def on_the_board(verb: str) -> bool:
    """Does the board run this verb as one SROT_MOVE? Asked of the verb table
    the driver itself uses (`srot_moves._build_params`), so no second list:
    an unmapped verb raises KeyError, a mapped one returns or refuses the
    sample fields with ValueError. The instruments use this to identify
    board motion and display the board's preconditions."""
    from mongla_control.fc.srot_moves import _build_params
    try:
        _build_params(verb, {'duration': 1.0, 'timeout': 1.0, 'target': -1.0, 'gain': 50.0})
    except KeyError:
        return False
    except ValueError:
        return True
    return True


def foxe(src: Path, preamble: str = '') -> tuple[dict, bytes]:
    """(the API's description of the extension, the .foxe bytes) for one panel dir."""
    own = (src / 'extension.js').read_text()
    code = preamble + vendored(src) + own
    name = f'batighor-{src.name}'
    digest = int(hashlib.sha256(code.encode()).hexdigest()[:8], 16)
    # The desktop app names a panel type `<displayName>.<panel>`, the web app
    # `<qualifiedName>.<panel>` from the API entry: both are QUALIFIED, so one
    # layout opens in either.
    info = {'name': name, 'publisher': PUBLISHER, 'version': f'1.0.{digest}',
            'displayName': QUALIFIED,
            'description': (own.splitlines() or [''])[0].lstrip('/ '),
            'license': 'see the mongla_ws repository', 'main': 'dist/extension.js'}
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('package.json', json.dumps(info, indent=2))
        z.writestr('dist/extension.js', code)
    ext_id = f'{PUBLISHER}.{name}'
    entry = {
        'id': ext_id, 'extensionId': ext_id, 'fileId': ext_id, 'scope': 'org',
        # Lichtblick names the panel type `<qualifiedName>.<panel name>`.
        'qualifiedName': QUALIFIED,
        'createdAt': '1970-01-01T00:00:00Z', 'updatedAt': '1970-01-01T00:00:00Z',
        **{k: info[k] for k in ('name', 'publisher', 'version', 'description', 'license')},
        'displayName': f'Batighor {src.name}',          # the web app's extension list
        'homepage': '', 'keywords': [], 'readme': '', 'changelog': '',
    }
    return entry, buf.getvalue()


def vendored(src: Path) -> str:
    """xterm.js and its sheet, when a panel directory carries them (the Terminal tab).

    The bundle is UMD: given a `module` it fills `module.exports` and touches nothing
    else, so it is run inside its own scope and never replaces the extension's exports.
    A panel without it still gets both names, empty, so one source serves all.
    """
    js, css = src / 'xterm.js', src / 'xterm.css'
    names = {'XTERM': js, 'XTERM_UNICODE11': src / 'xterm-addon-unicode11.js'}
    if not js.is_file():
        return ''.join(f'const {n} = null;\n' for n in names) + 'const XTERM_CSS = "";\n'
    out = ''.join(
        f'const {n} = (() => {{ const module = {{ exports: {{}} }}; const exports = module.exports;\n'
        + f.read_text() + '\nreturn module.exports; })();\n' if f.is_file() else f'const {n} = null;\n'
        for n, f in names.items())
    return out + f'const XTERM_CSS = {json.dumps(css.read_text() if css.is_file() else "")};\n'


def theme_css(panels_dir: Path) -> str:
    """theme/batighor.css, which a panel adds to a page that does not link it.

    Kutum's page links it (serve.py); the desktop app's page is not Kutum's,
    so the look travels inside each panel. Empty when not installed.
    """
    css = panels_dir.parent / 'theme' / 'batighor.css'
    if not css.is_file():
        return ''
    # The fonts inline: the desktop app's page is file://, where /theme/fonts/
    # names nothing, so every panel drew in a fallback face (2026-12-18).
    # Installed, they sit beside the sheet; in the source tree, in the site's assets.
    dirs = (css.parent / 'fonts', css.resolve().parents[3] / 'docs' / 'assets' / 'fonts')

    def inline(m):
        f = next((d / f'{m.group(1)}.woff2' for d in dirs if (d / f'{m.group(1)}.woff2').is_file()), None)
        if f is None:
            return m.group(0)
        return f'url("data:font/woff2;base64,{base64.b64encode(f.read_bytes()).decode()}")'
    return re.sub(r'url\("/theme/fonts/([\w-]+)\.woff2"\)', inline, css.read_text())


def extensions(panels_dir: Path) -> dict:
    """extension id -> (entry, foxe bytes), for every panel directory."""
    from mongla_batighor.seat import CAMERAS, TUNABLE
    pre = (f'const VERBS = {json.dumps(verbs(), sort_keys=True)};\n'
           f'const TUNABLE = {json.dumps({k: v.__name__ for k, v in TUNABLE.items()})};\n'
           f'const CAMERAS = {json.dumps(list(CAMERAS))};\n'
           f'const THEME_CSS = {json.dumps(theme_css(panels_dir))};\n'
           + (panels_dir / 'common.js').read_text())
    out = {}
    for d in sorted(p for p in panels_dir.iterdir() if (p / 'extension.js').is_file()):
        entry, data = foxe(d, pre)
        out[entry['id']] = (entry, data)
    return out


def api_bundle(web: Path) -> tuple[str, str, bytes] | None:
    """(the bundle's name, the name it is served as, its bytes with the API on).

    None when the build has no `main.<hash>.js`. ValueError when the switch
    is not there exactly once: a new Lichtblick that moved it must be read
    again, not served half-working.
    """
    index = web / 'index.html'
    if not index.is_file():
        return None
    m = _MAIN.search(index.read_text(errors='replace'))
    if not m:
        return None
    raw = (web / m.group(0)).read_bytes()
    patched, n = _API_OFF.subn(rb'apiUrl:"' + API.encode() + rb'",\1', raw)
    if n != 1:
        raise ValueError(f'{m.group(0)}: the apiUrl switch was found {n} times, '
                         'expected once; read the new release before serving it')
    # A new name: a browser keeps the old bundle for a year (it is immutable
    # by its hash), so the changed one must not answer to the same name.
    return m.group(0), m.group(0).replace('.js', '.api.js'), patched
