"""test -- a scratch bench mission, retargeted 2026-09-28.

It used to steer on `rescue`, which no shipped model emits: the
`gate_rescue_repair` graph was retired because it measured +0.0 points of
separation between gate-present and gate-absent footage, against +84.2 at 0.30
for `gate_sharks` (measured-bars section 59). The weights are at
~/models/retired/.

Retargeted to `gate` rather than retired with it, because
this is a scratch file for exercising the verbs and the PROP it points at is
incidental -- the alignment behaviour it tests is the same.

It called `vision.anchor_snap / anchor_align / anchor_clear`, which came from
an experiment (commit 8061acb6) that never merged; those lines were removed
because the mission died on them with an AttributeError.
"""
_FWD = '/arati_detector_forward'

SEARCH_TIME = 5
def run(arati, log=None):
    arati.mission_reset()
    # arati.countdown(5)
    arati.arm()
    arati.set_depth(-0.3, timeout=10)
    arati.pause(2)
    arati.resume_detector('forward')
    arati.set_model('gate_sharks', node=_FWD)
    arati.set_conf(0.60)
    arati.set_classes('gate,shark,shaw_fish', node=_FWD)
    arati.move_left(5, gain=30)
    arati.move_forward(2, gain=30)
    arati.vision.align(
        'gate', camera='forward', lat=0, lat_gain=40,hold=2,
        err=0, gain=20, duration=15)
    
    
    arati.vision.move(
        'gate', camera='forward', hold = 2, 
        fwd=45, mode='area',
        gain=30, duration=10)
    
    arati.set_depth(-0.7, timeout=10)
    
    arati.move_forward(4, gain=35)
    arati.set_depth(-0.5, timeout=10)

    # arati.style_roll(flips=5)

    arati.pause(1.0)
    arati.stop()
    arati.disarm()
    arati.pause_detector('forward')
    
