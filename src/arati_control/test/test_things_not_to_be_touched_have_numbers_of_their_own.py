"""The board tells by a thing's number whether it may be touched (`seen.Teller.never`)."""
from arati_control.fc.srot_protocol import KEEP_CLEAR_FROM
from arati_control.seen import Teller


def test_the_list_is_exact_each_time_and_numbers_are_never_shared():
    t = Teller()
    names = ['final_gate', 'orange_flare', 'flare_red', 'flare_yellow', 'flare_blue']
    for n in names:
        t.number(n)
    assert t.never(['orange_flare']) == (['orange_flare'], [])
    assert t.never(['Orange_Flare']) == ([], [])                    # said again: nothing changes
    for k in range(400):                                            # a long run, flying to one flare after another
        go = names[2 + k % 3]
        t.never(['orange_flare', *(n for n in names[2:] if n != go)])
        t.renew(names[k % 5])
        assert t.number(go) < KEEP_CLEAR_FROM and t.number('final_gate') < KEEP_CLEAR_FROM
        assert all(t.number(n) >= KEEP_CLEAR_FROM for n in names[1:] if n != go)
        assert len(set(t.numbers.values())) == 5 and all(1 <= n <= 254 for n in t.numbers.values())
