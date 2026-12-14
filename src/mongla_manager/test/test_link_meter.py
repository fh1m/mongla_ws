"""The link meter says what is arriving now, and keeps absence absent."""
import math

from mongla_manager.link_meter import LINE_BYTES_PER_S, LinkMeter


class Frame:
    def __init__(self, kind, nbytes, **fields):
        self.kind, self.nbytes = kind, nbytes
        self.__dict__.update(fields)

    def get_type(self):
        return self.kind

    def get_msgbuf(self):
        if self.nbytes is None:
            raise AttributeError('a bad frame has no buffer')
        return b'x' * self.nbytes


def test_rates_and_bytes_over_the_window():
    m = LinkMeter(window_s=2.0)
    for i in range(100):                       # 50 Hz of 40-byte frames for 2 s
        m.note(Frame('ATTITUDE', 40), i * 0.02)
    m.note(Frame('HEARTBEAT', 21), 1.5)
    bps, rates = m.read(1.99)
    assert rates == {'ATTITUDE': 50.0, 'HEARTBEAT': 0.5}
    assert bps == (100 * 40 + 21) / 2.0


def test_a_stream_that_stopped_reads_zero_not_its_average():
    m = LinkMeter(window_s=2.0)
    for i in range(100):
        m.note(Frame('ATTITUDE', 40), i * 0.02)
    assert m.read(10.0) == (0.0, {})


def test_the_boards_own_counters_are_absent_until_sys_status_arrives():
    m = LinkMeter()
    assert math.isnan(m.drop_pct) and math.isnan(m.errors)
    m.note(Frame('SYS_STATUS', 43, drop_rate_comm=250, errors_comm=3), 0.0)
    assert m.drop_pct == 2.5 and m.errors == 3.0


def test_a_frame_with_no_buffer_counts_and_never_raises():
    m = LinkMeter(window_s=1.0)
    m.note(Frame('BAD_DATA', None), 0.0)       # the reader thread must not die here
    assert m.read(0.5) == (0.0, {'BAD_DATA': 1.0})


def test_the_line_is_the_board_baud_8n1():
    from mongla_manager.connection_config import SROT_BAUD
    assert LINE_BYTES_PER_S == SROT_BAUD / 10 == 11520


class Seq(Frame):
    """A frame with a MAVLink sequence number and a source."""
    def __init__(self, kind, seq, src=(1, 1)):
        super().__init__(kind, 30)
        self._seq, self._src = seq, src

    def get_seq(self):
        return self._seq

    def get_srcSystem(self):
        return self._src[0]

    def get_srcComponent(self):
        return self._src[1]


def test_frames_the_board_sent_and_we_never_parsed_are_counted():
    m = LinkMeter(window_s=2.0)
    seqs = [s % 256 for s in range(250, 300) if s not in (260, 261, 262)]   # 3 lost, across the wrap
    for i, s in enumerate(seqs):
        m.note(Seq('ATTITUDE', s), i * 0.02)
    assert m.read_loss(0.99) == (3, 47 + 3)


def test_two_sources_keep_their_own_sequence():
    m = LinkMeter(window_s=2.0)
    for i in range(20):
        m.note(Seq('ATTITUDE', i, (1, 1)), i * 0.02)
        m.note(Seq('HEARTBEAT', 100 + i, (255, 190)), i * 0.02 + 0.01)
    assert m.read_loss(0.5)[0] == 0


def test_loss_ages_out_of_the_window_and_bad_frames_are_counted():
    m = LinkMeter(window_s=1.0)
    m.note(Seq('ATTITUDE', 0), 0.0)
    m.note(Seq('ATTITUDE', 10), 0.1)            # 9 lost
    m.note(Frame('BAD_DATA', None), 0.2)
    assert m.read_loss(0.5) == (9, 11) and m.read_bad(0.5) == 1
    assert m.read_loss(5.0) == (0, 0) and m.read_bad(5.0) == 0


def test_a_frame_delivered_twice_is_not_255_lost():
    m = LinkMeter()
    m.note(Seq('ATTITUDE', 10), 0.00)
    m.note(Seq('ATTITUDE', 10), 0.01)
    assert m.read_loss(0.02) == (0, 1)


def test_a_late_frame_takes_back_the_loss_it_was_counted_as():
    m = LinkMeter()
    for i, seq in enumerate((8, 10, 9, 11)):       # 9 arrives after 10
        m.note(Seq('ATTITUDE', seq), i * 0.01)
    assert m.read_loss(0.05) == (0, 4)


def test_a_late_frame_whose_skip_left_the_window_is_not_negative_loss():
    m = LinkMeter(window_s=0.1)
    m.note(Seq('ATTITUDE', 8), 0.00)
    m.note(Seq('ATTITUDE', 10), 0.01)
    m.note(Seq('ATTITUDE', 9), 0.12)
    assert m.read_loss(0.12) == (0, 1)


def test_a_reboot_is_not_counted_as_loss():
    """The sequence restarts at 0 after over a second of silence."""
    m = LinkMeter()
    m.note(Seq('ATTITUDE', 200), 0.0)
    m.note(Seq('HEARTBEAT', 0), 1.8)
    m.note(Seq('ATTITUDE', 1), 1.81)
    assert m.read_loss(1.9) == (0, 3)


def test_a_gap_shorter_than_the_wrap_is_still_counted_in_full():
    """The 0.16 to 0.55 s IMU gaps this meter exists to explain, at 200 Hz."""
    m = LinkMeter()
    m.note(Seq('ATTITUDE', 0), 0.0)
    m.note(Seq('ATTITUDE', 110), 0.55)
    assert m.read_loss(0.6) == (109, 111)
