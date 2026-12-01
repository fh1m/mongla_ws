"""A deck or parameter file that says one thing twice, or the wrong kind of thing,
is refused with a message naming it (issues #346 #347 #348 #389 #416 #417 #426)."""
import pytest

from mongla_runtime import launch_defaults as ld
from mongla_runtime import params_file as pf


@pytest.mark.parametrize('wanted,live', [(True, 1), (False, 0), ([False], [0]),
                                         ([True, 2], [1, 2]), (1, True)])
def test_a_bool_and_an_int_are_different_values(wanted, live):
    assert pf.overridden({'x': wanted}, {'x': live})


@pytest.mark.parametrize('wanted,live', [(True, True), (1, 1.0), ([0.5, 1], [0.5, 1.0])])
def test_equal_values_are_not_overrides(wanted, live):
    assert pf.overridden({'x': wanted}, {'x': live}) == []


@pytest.mark.parametrize('params', [{'a.b': 1, 'a': {'b': 2}}, {'a': {'b': 2}, 'a.b': 1}])
def test_a_parameter_given_dotted_and_nested_is_refused(params):
    with pytest.raises(ValueError, match="'a.b'"):
        pf.flatten(params)


def test_two_sections_for_one_node_are_refused():
    body = {'probe': {'ros__parameters': {'x': 1}},
            '/probe': {'ros__parameters': {'x': 2}}}
    with pytest.raises(ValueError, match='probe'):
        pf.section_for(body, 'probe')
    assert pf.section_for({'/probe': {'ros__parameters': {'x': 2}}}, 'probe') == {'x': 2}


def test_unknown_keys_of_mixed_types_are_named():
    assert len(pf.unknown([42, 'misspelled'], ['known'])) == 2


def _deck(tmp_path, text):
    p = tmp_path / 'bringup.yaml'
    p.write_text(text)
    return p


def test_two_spellings_of_one_node_are_refused(tmp_path):
    p = _deck(tmp_path, 'nodes:\n  example: {count: 1}\n  /example: {count: 2}\n')
    with pytest.raises(RuntimeError, match="'example' and '/example'"):
        ld.read_nodes(p)


@pytest.mark.parametrize('text', ['false\n', '[a, b]\n'])
def test_a_deck_that_is_not_a_mapping_is_refused(tmp_path, text):
    p = _deck(tmp_path, text)
    with pytest.raises(RuntimeError, match='expected'):
        ld.read(p, {'vision'})
    with pytest.raises(RuntimeError, match='expected'):
        ld.read_nodes(p)


def test_a_false_launch_section_is_refused(tmp_path):
    with pytest.raises(RuntimeError, match='launch'):
        ld.read(_deck(tmp_path, 'launch: false\n'), {'vision'})


def test_an_empty_deck_is_still_empty(tmp_path):
    assert ld.read(_deck(tmp_path, ''), {'vision'}) == {}
    assert ld.read_nodes(_deck(tmp_path, '')) == {}


def test_mixed_key_types_are_named_not_a_type_error(tmp_path):
    p = _deck(tmp_path, '42: true\nmisspelled: false\n')
    with pytest.raises(RuntimeError) as e:
        ld.read(p, {'vision'})
    assert '42' in str(e.value) and 'misspelled' in str(e.value)
