from go2_piper_bringup.nav_pick_coordinator import as_bool


def test_launch_bool_string_false_disables_auto_goal():
    assert as_bool(False) is False
    assert as_bool("false") is False
    assert as_bool("False") is False
    assert as_bool("0") is False
    assert as_bool("true") is True
    assert as_bool("1") is True
