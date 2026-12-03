"""The interface stand-in in conftest.py must read sections and constants as
rosidl does (issues #351, #413): Move.action uses `---` inside comments, and a
constant declaration is not a field."""
import importlib.util
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location('_loc_conftest', _HERE / 'conftest.py')
stub = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(stub)


def test_a_rule_inside_a_comment_is_not_a_section(tmp_path):
    f = tmp_path / 'X.action'
    f.write_text('# --- a rule in a comment ---\nfloat32 a\n---\n'
                 'uint8 OK=0\nuint8 code\n---\nfloat32 progress\n')
    goal, result, feedback = stub._sections(f)
    assert goal[0] == {'a': 'float32'}
    assert result[0] == {'code': 'uint8'} and result[1] == {'OK': 0}
    assert feedback[0] == {'progress': 'float32'}


def test_a_constant_is_an_attribute_not_a_field(tmp_path):
    f = tmp_path / 'M.msg'
    f.write_text('uint8 mode\nuint8 MODE = 1   # spaced\nstring NAME="x"\n')
    fields, consts = stub._sections(f)[0]
    cls = stub._make('M', fields, consts)
    assert cls.get_fields_and_field_types() == {'mode': 'uint8'}
    assert cls.MODE == 1 and cls.NAME == 'x'


def test_the_real_move_action_has_three_sections_and_its_result_codes():
    parts = stub._sections(stub._IFACE / 'action' / 'Move.action')
    assert len(parts) == 3
    goal, result = parts[0][0], parts[1]
    assert 'cmd' in goal and 'gain' in goal
    assert result[1]['SUCCEEDED'] == 0 and 'SUCCEEDED' not in result[0]
