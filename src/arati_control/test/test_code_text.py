"""`tools/code_text.py`: what the source-text guards read (issue #22)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / 'tools'))
from code_text import code_only  # noqa: E402

_SRC = '''
def f(x):
    """Mentions register('allocator') in a docstring."""
    # self._health.register('allocator', g)
    y = g(x = 1)          # aligned and commented
    return y
'''


def test_a_commented_out_call_is_absent():
    assert "register('allocator'" not in code_only(_SRC)


def test_a_docstring_cannot_satisfy_a_guard():
    assert 'Mentions' not in code_only(_SRC)


def test_spacing_cannot_dodge_a_not_in_check():
    assert 'g(x=1)' in code_only(_SRC)


def test_string_literals_that_are_code_survive():
    assert "'near'" in code_only("cfg = {'variant': 'near'}")


def test_an_indented_method_body_parses():
    assert 'return 1' in code_only('    def m(self):\n        return 1\n')


def test_a_mixin_imported_under_an_alias_is_read_too(tmp_path):
    """Issue #355: `from .setup import SetupMixin as Setup` and `class N(Setup)`
    left the mixin's file out of the class's source."""
    from code_text import mixin_files, source_of
    (tmp_path / 'setup.py').write_text('class SetupMixin:\n    MARK = 1\n')
    node = tmp_path / 'node.py'
    node.write_text('from .setup import SetupMixin as Setup\n\nclass N(Setup):\n    pass\n')
    assert mixin_files(node) == [tmp_path / 'setup.py']
    assert 'MARK = 1' in source_of(node)
