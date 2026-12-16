from ares_mission import mission_states as ms


def test_all_states_have_labels():
    assert set(ms.ALL_STATES) == set(ms.STATE_LABELS)
    assert len(ms.ALL_STATES) == 10


def test_phases():
    assert ms.phase_of(ms.DISPATCH_R1) == 1
    assert ms.phase_of(ms.SEARCHING) == 1
    assert ms.phase_of(ms.VICTIM_FOUND) == 2
    assert ms.phase_of(ms.DISPATCH_R2) == 3
    assert ms.phase_of(ms.DELIVERING) == 3
    assert ms.phase_of(ms.RETURNING) == 4
    assert ms.phase_of(ms.DONE) == 4
    assert ms.phase_of(ms.IDLE) is None
    assert ms.phase_of(ms.INITIALIZING) is None
    assert ms.phase_of(ms.ERROR) is None
    assert set(ms.STATE_PHASES.values()) == set(ms.PHASE_LABELS)


def test_unknown_state():
    assert not ms.is_valid('FOO')
    assert ms.label_of('FOO') == 'FOO'
    assert ms.phase_of('FOO') is None
