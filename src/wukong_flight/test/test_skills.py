# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the pre-flight plan check."""

import math

import pytest

from wukong_flight.skills import (Box, check_plan, GoTo, Hover, Land, leaves_lot, Limits,
                                  off_lot, on_lot, ReturnHome, Scan, Takeoff, TakePhoto)

# The house in sim/models/wukong_house, 15 m north of home: footprint
# north 11..19, east -5..5, ridge at 5.3 m.
HOUSE = Box(north_min=11, north_max=19, east_min=-5, east_max=5, top=5.3, name='house')
LIMITS = Limits(no_fly=(HOUSE,))


def test_good_plan_passes():
    plan = [Takeoff(5), GoTo(6, 0, 4.5, look_at=(11, 0)), TakePhoto('south gutter'),
            ReturnHome()]
    assert check_plan(plan, LIMITS).ok


def test_structure_rules():
    assert not check_plan([], LIMITS).ok
    errors = check_plan([GoTo(1, 0, 3), Takeoff(5), Hover(1)], LIMITS).errors
    text = ' '.join(errors)
    assert 'first skill must be takeoff' in text
    assert 'last skill must be land' in text
    assert 'takeoff is only allowed as the first skill' in text
    assert not check_plan([Takeoff(5), Land(), Hover(1), Land()], LIMITS).ok


def test_altitude_and_distance_limits():
    assert not check_plan([Takeoff(40), Land()], LIMITS).ok
    # A takeoff to 20 m at the most; a climb after it, once the drain is measured, goes on.
    assert check_plan([Takeoff(20), GoTo(0, 0, 30), Land()], LIMITS).ok
    assert check_plan([Takeoff(20.1), Land()], LIMITS).errors == [
        'skill 1 (Takeoff): takeoff to 20.1 m, the limit is 20.0 m; climb on from there']
    assert not check_plan([Takeoff(5), GoTo(0, 0, 0.5), Land()], LIMITS).ok
    assert not check_plan([Takeoff(5), GoTo(60, 0, 5), Land()], LIMITS).ok
    assert not check_plan([Takeoff(5), Hover(600), Land()], LIMITS).ok


def test_path_through_the_house_is_rejected():
    # Straight across the house at roof height.
    errors = check_plan([Takeoff(5), GoTo(25, 0, 5), Land()], LIMITS).errors
    assert any('no-fly box house' in e for e in errors)


def test_margin_is_enforced():
    # 1 m south of the wall: inside the 2 m margin.
    assert not check_plan([Takeoff(5), GoTo(10, 0, 5), Land()], LIMITS).ok
    # 3 m south of the wall: fine.
    assert check_plan([Takeoff(5), GoTo(8, 0, 5), Land()], LIMITS).ok


def test_flying_over_with_clearance_is_allowed():
    # Ridge 5.3 m + 2 m margin = 7.3 m; cross at 9 m.
    assert check_plan([Takeoff(9), GoTo(25, 0, 9), ReturnHome()], LIMITS).ok


def test_landing_onto_the_roof_is_rejected():
    errors = check_plan([Takeoff(9), GoTo(15, 0, 9), Land()], LIMITS).errors
    assert any('descends into no-fly box' in e for e in errors)


def test_empty_photo_label_is_rejected():
    assert not check_plan([Takeoff(5), TakePhoto('  '), Land()], LIMITS).ok


def test_start_position_is_used_for_home_and_distance():
    # Taking off at (40, 0): going to (85, 0) is 45 m away, within the 50 m limit.
    assert check_plan([Takeoff(5), GoTo(85, 0, 5), ReturnHome()], Limits(),
                      start=(40, 0)).ok
    # Taking off right next to the house: the climb itself is inside the margin.
    assert not check_plan([Takeoff(5), Land()], LIMITS, start=(10, 0)).ok


def test_rotated_box():
    from wukong_flight.skills import RotatedBox
    # 10 x 4 box along bearing 45 (north-east), centred at (10, 10).
    box = RotatedBox((10, 10), 10, 4, 45, 6, 'h')
    assert box.contains(10 + 3, 10 + 3, 2)          # along the long axis
    assert not box.contains(10 + 3, 10 - 3, 2)      # 4.2 m across: outside
    assert not box.contains(10, 10, 7)              # above
    assert box.inflated(2).contains(10 + 2, 10 - 2, 7)


def test_cylinder_and_rotated_box_in_check_plan():
    from wukong_flight.skills import Cylinder
    lim = Limits(no_fly=(Cylinder((15, 0), 5, 6, 'tree'),))
    assert not check_plan([Takeoff(4), GoTo(25, 0, 4), ReturnHome()], lim).ok
    assert check_plan([Takeoff(9), GoTo(25, 0, 9), ReturnHome()], lim).ok


def test_continuation_check_starts_from_current_position():
    # In flight at (8, 0, 5): the rest of the plan must not start with takeoff
    # and is checked from there.
    assert check_plan([GoTo(8, 5, 5), ReturnHome()], LIMITS, initial=(8, 0, 5)).ok
    assert not check_plan([Takeoff(5), ReturnHome()], LIMITS, initial=(8, 0, 5)).ok
    errors = check_plan([GoTo(25, 0, 5), ReturnHome()], LIMITS, initial=(8, 0, 5)).errors
    assert any('no-fly box house' in e for e in errors)


def test_height_field_blocks_paths_over_low_and_high_parts():
    from wukong_flight.skills import HeightField
    # An L-shaped building: a 6 m main part and a 3 m annex, 0.5 m cells.
    cells = {}
    for i in range(20, 36):             # north 10..18
        for j in range(-10, 10):        # east -5..5
            cells[(i, j)] = 6.0
    for i in range(20, 30):             # annex east of it: north 10..15, east 5..10
        for j in range(10, 20):
            cells[(i, j)] = 3.0
    hf = HeightField((0.0, 0.0), 0.5, cells, 'house')
    assert hf.contains(12, 0, 5.9) and not hf.contains(12, 0, 6.1)
    assert hf.contains(12, 7, 2.9) and not hf.contains(12, 7, 3.1)
    lim = Limits(no_fly=(hf,))
    # Over the annex at 4.5 m: within 2 m of its 3 m roof -> rejected; at 5.5 m fine.
    assert not check_plan([Takeoff(4.5), GoTo(12, 7.5, 4.5), Land()], lim, start=(0, 7.5)).ok
    assert check_plan([Takeoff(5.5), GoTo(9, 12.5, 5.5), ReturnHome()], lim,
                      start=(0, 12.5)).ok
    # Margin is kept sideways too: 1.5 m south of the wall is too close. Grid
    # cells make it up to one cell diagonal more conservative, never less.
    assert not check_plan([Takeoff(4), GoTo(8.5, 0, 4), Land()], lim).ok
    assert check_plan([Takeoff(4), GoTo(7.0, 0, 4), ReturnHome()], lim).ok


def test_a_plan_that_starts_within_the_margin_must_get_out_first():
    """Something seen only once the drone was there: out, never nearer, before anything else."""
    here = (9.5, 0.0, 5.0)                                    # 1.5 m south of the wall
    assert check_plan([GoTo(7.0, 0.0, 5.0), Scan('x'), ReturnHome()], LIMITS, initial=here).ok
    # Along the wall is no nearer. 沿着墙走不算更近。
    assert check_plan([GoTo(9.5, 4.0, 5.0), GoTo(7.0, 4.0, 5.0), ReturnHome()], LIMITS,
                      initial=here).ok
    errors = check_plan([GoTo(10.0, 0.0, 5.0), ReturnHome()], LIMITS, initial=here).errors
    assert any('nearer no-fly box house than it starts' in e for e in errors)
    errors = check_plan([Scan('x'), GoTo(7.0, 0.0, 5.0), ReturnHome()], LIMITS,
                        initial=here).errors
    assert any('move out of it first' in e for e in errors)


def test_a_plan_that_starts_in_a_zone_itself_may_only_back_out():
    """Starting 0.1 m inside the wall: straight out passes, 2 m further in first does not."""
    here = (11.1, 0.0, 5.0)
    assert check_plan([GoTo(7.0, 0.0, 5.0), ReturnHome()], LIMITS, initial=here).ok
    errors = check_plan([GoTo(13.1, 0.0, 5.0), GoTo(7.0, 0.0, 5.0), ReturnHome()], LIMITS,
                        initial=here).errors
    assert any('deeper into no-fly box house than the plan starts' in e for e in errors)
    # Nor a little further in on each leg. 每段只深一点也不行。
    errors = check_plan([GoTo(11.15, 0.0, 5.0), GoTo(11.2, 0.0, 5.0), GoTo(7.0, 0.0, 5.0),
                         ReturnHome()], LIMITS, initial=here).errors
    assert any('deeper into no-fly box house' in e for e in errors)
    # Deep inside, no way out can be checked. 在很深处，任何退出路线都无法检查。
    errors = check_plan([GoTo(7.0, 0.0, 2.0), ReturnHome()], LIMITS,
                        initial=(15.0, 0.0, 2.0)).errors
    assert any('inside no-fly box house' in e for e in errors)


def test_next_to_a_height_field_wall_is_in_the_zone_itself():
    """A height field's zone reaches a cell past what was seen: 0.1 m off the wall is in it."""
    from wukong_flight.skills import HeightField
    cells = {(i, j): 6.0 for i in range(20, 36) for j in range(-10, 10)}   # north 10..18
    lim = Limits(no_fly=(HeightField((0.0, 0.0), 0.5, cells, 'house'),))
    here = (9.9, 0.0, 4.0)
    assert lim.no_fly[0].inflated(0.0).contains(*here)
    assert check_plan([GoTo(7.0, 0.0, 4.0), ReturnHome()], lim, initial=here).ok
    errors = check_plan([GoTo(12.0, 0.0, 4.0), GoTo(7.0, 0.0, 4.0), ReturnHome()], lim,
                        initial=here).errors
    assert any('deeper into no-fly box house' in e for e in errors)


def test_how_deep_a_point_is_in_each_kind_of_zone():
    from wukong_flight.skills import Cylinder, HeightField, RotatedBox
    assert HOUSE.depth(11.3, 0.0, 2.0, 2.0) == pytest.approx(0.3)
    assert HOUSE.depth(15.0, 0.0, 4.8, 2.0) == pytest.approx(0.5)      # 0.5 m under the top
    assert HOUSE.depth(15.0, 0.0, 1.0, 2.0) == 2.0                      # at most the limit
    assert HOUSE.depth(10.0, 0.0, 1.0, 2.0) == 0.0                      # outside
    box = RotatedBox((10, 10), 10, 4, 45, 6, 'h')
    assert box.depth(10 + 3, 10 + 3, 2, 5.0) == pytest.approx(5 - math.hypot(3, 3))
    assert Cylinder((0, 0), 5, 6).depth(3, 0, 1, 5.0) == pytest.approx(2.0)
    hf = HeightField((0.0, 0.0), 0.5, {(i, 0): 6.0 for i in range(10)})   # north 0..5, 0.5 wide
    assert hf.depth(2.0, 0.1, 5.0, 2.0) == pytest.approx(0.1)          # 0.1 m from its west side
    assert hf.depth(4.8, 0.25, 5.0, 2.0) == pytest.approx(0.2)         # 0.2 m from its north end
    assert hf.depth(2.0, 0.25, 5.9, 2.0) == pytest.approx(0.1)         # 0.1 m under the top


def test_a_zone_may_keep_a_margin_of_its_own():
    """A tree keeps 3 m, the house the limits' 2 m: 2.5 m from each, only the house passes."""
    from wukong_flight.skills import Cylinder, margin_of
    tree = Cylinder((0.0, 10.0), 1.0, 8.0, 'tree', margin=3.0)
    lim = Limits(no_fly=(HOUSE, tree))
    assert margin_of(HOUSE, lim) == 2.0 and margin_of(tree, lim) == 3.0
    assert check_plan([Takeoff(5), GoTo(8.5, 0, 5), ReturnHome()], lim).ok
    errors = check_plan([Takeoff(5), GoTo(0, 6.5, 5), ReturnHome()], lim).errors
    assert any('within 3.0 m of no-fly box tree' in e for e in errors)
    # Within its margin, a plan must get out of the tree's 3 m too.
    here = (0.0, 7.0, 5.0)
    assert check_plan([GoTo(0.0, 5.5, 5.0), Scan('x'), ReturnHome()], lim, initial=here).ok
    errors = check_plan([GoTo(0.0, 6.5, 5.0), Scan('x'), ReturnHome()], lim,
                        initial=here).errors
    assert any('within 3.0 m of no-fly box tree: move out of it first' in e for e in errors)


# An L-shaped lot round the takeoff point: north -4..30, east -5.5..5.5, and a strip to
# the east at the front (north -4..4, east 5.5..12). L 形地块。
LOT = ((-4.0, -5.5), (-4.0, 12.0), (4.0, 12.0), (4.0, 5.5), (30.0, 5.5), (30.0, -5.5))


def test_a_point_is_on_the_lot_inside_it_or_on_its_edge():
    assert on_lot(LOT, 0.0, 0.0) and on_lot(LOT, 2.0, 10.0) and on_lot(LOT, 30.0, 0.0)
    assert not on_lot(LOT, 10.0, 8.0) and not on_lot(LOT, -5.0, 0.0)
    assert on_lot((), 100.0, 100.0)                         # no lot given: anywhere
    assert off_lot(LOT, 10.0, 8.0) == pytest.approx(2.5) and off_lot(LOT, 0.0, 0.0) == 0.0


def test_a_leg_may_not_leave_the_lot_even_between_two_points_on_it():
    assert leaves_lot((2.0, 10.0), (20.0, 4.0), LOT, 0.25) is not None    # across the notch
    assert leaves_lot((2.0, 10.0), (2.0, 0.0), LOT, 0.25) is None
    lim = Limits(lot=LOT)
    plan = [Takeoff(5), GoTo(2, 10, 5), GoTo(20, 4, 5), ReturnHome()]
    errors = check_plan(plan, lim).errors
    assert len(errors) == 1 and 'skill 3' in errors[0] and 'leaves the lot' in errors[0]
    assert check_plan([Takeoff(5), GoTo(2, 10, 5), GoTo(2, 0, 5), GoTo(20, 0, 5), ReturnHome()],
                      lim).ok


def test_a_plan_made_in_flight_off_the_lot_may_only_come_back_onto_it():
    lim = Limits(lot=LOT)
    drifted = (10.0, 5.8, 6.0)                                # 0.3 m off its east edge
    assert check_plan([GoTo(10.0, 4.0, 6.0), ReturnHome()], lim, initial=drifted).ok
    assert not check_plan([GoTo(10.0, 6.5, 6.0), ReturnHome()], lim, initial=drifted).ok
    # Back over it, not off again by as much as it started (Codex, PR 19).
    # 回到地块上方以后，不能再按起点的偏出距离出去。
    errors = check_plan([GoTo(10.0, 4.0, 6.0), GoTo(20.0, 5.8, 6.0), GoTo(25.0, 5.8, 6.0),
                         ReturnHome()], lim, initial=drifted).errors
    assert errors and 'skill 2' in errors[0] and 'leaves the lot' in errors[0]
    # Still off it, no further off than it is now. 仍在地块外时，不能比此刻更远。
    assert not check_plan([GoTo(12.0, 5.6, 6.0), GoTo(14.0, 5.8, 6.0), GoTo(14.0, 4.0, 6.0),
                           ReturnHome()], lim, initial=drifted).ok


def test_a_height_fields_margin_is_measured_not_rounded_to_cells():
    """3.3 m off a crown's cell is outside its 3 m; the cells it was rounded to reach 3.8 m."""
    from wukong_flight.skills import HeightField
    crown = HeightField((0.0, 0.0), 0.5, {(0, 0): 9.0}, 'crown', margin=3.0)   # north 0..0.5
    assert crown.inflated(3.0).contains(0.5 + 3.3, 0.25, 6.0)          # whole cells
    assert not crown.within(3.0).contains(0.5 + 3.3, 0.25, 6.0)        # measured
    assert crown.within(3.0).contains(0.5 + 2.9, 0.25, 6.0)
    assert crown.within(3.0).contains(0.5 + 2.0, 0.5 + 2.0, 6.0)       # 2.83 m, diagonally
    assert not crown.within(3.0).contains(0.5 + 2.2, 0.5 + 2.2, 6.0)   # 3.11 m
    assert not crown.within(3.0).contains(0.5 + 1.0, 0.25, 12.5)       # above its top + 3 m
    lim = Limits(no_fly=(crown,))
    assert check_plan([GoTo(3.8, 5.0, 6.0), Land()], lim, initial=(3.8, -5.0, 6.0)).ok
    errors = check_plan([GoTo(3.3, 5.0, 6.0), Land()], lim, initial=(3.3, -5.0, 6.0)).errors
    assert any('comes within 3.0 m of no-fly box crown' in e for e in errors)


def test_whatever_is_measured_within_a_margin_is_within_its_cells():
    """The exact test only lets through what the cells' test would have refused, never less."""
    import random
    from wukong_flight.skills import HeightField
    rnd = random.Random(5)
    cells = {(rnd.randrange(-6, 6), rnd.randrange(-6, 6)): rnd.uniform(2, 9) for _ in range(30)}
    field = HeightField((0.3, -0.2), 0.5, cells, 'trees', margin=3.0)
    for _ in range(4000):
        p = (rnd.uniform(-8, 8), rnd.uniform(-8, 8), rnd.uniform(0, 14))
        if field.within(3.0).contains(*p):
            assert field.inflated(3.0).contains(*p)
        if field.inflated(0.0).contains(*p):
            assert field.within(0.5).contains(*p)          # the zone itself, in every margin


def _crown(north, east, name='crown'):
    """Return a crown's cells from (north, east): 1.5 m square, 9 m tall, tree margin 3 m."""
    from wukong_flight.skills import HeightField
    cells = {(i, j): 9.0 for i in range(3) for j in range(3)}
    return HeightField((north, east), 0.5, cells, name, margin=3.0)


def test_a_margin_stops_at_the_open_columns_edge():
    """A crown 2.6 m off closes the takeoff point with its 3 m; the column 2.5 m round it not."""
    crown = _crown(2.6, -0.75)                     # north 2.6..4.1, east -0.75..0.75
    plan = [Takeoff(6.0), Scan('look round'), GoTo(0.0, 0.0, 2.0), TakePhoto('overview'),
            ReturnHome()]
    assert not check_plan(plan, Limits(no_fly=(crown,))).ok
    column = Limits(no_fly=(crown,), column_radius=2.5, column_body=1.75)
    assert check_plan(plan, column).ok
    # Where the body is wholly inside it, 0.75 m round the axis. 机体整个在通道内的范围。
    assert check_plan([Takeoff(6.0), GoTo(0.7, 0.0, 6.0), Scan('x'), ReturnHome()], column).ok
    # Out of it the margin holds as ever: away from the crown, but not nearer it.
    # 出了通道，余量照常：可以远离树冠，不能更靠近。
    assert check_plan([Takeoff(6.0), GoTo(-3.0, 0.0, 6.0), Scan('x'), ReturnHome()],
                      column).ok
    # Out of the column a leg starts at its edge, 0.75 m from the axis and 1.85 m from the
    # crown: no nearer than there. 出通道的一段从边界算起，不能比那里更近。
    assert check_plan([Takeoff(6.0), GoTo(0.9, 0.0, 6.0), ReturnHome()], column).ok
    errors = check_plan([Takeoff(6.0), GoTo(1.5, 0.0, 6.0), ReturnHome()], column).errors
    assert errors == ['skill 2 (GoTo): path from (N 0.0, E 0.0, alt 6.0) to '
                      '(N 1.5, E 0.0, alt 6.0) goes nearer no-fly box crown than it starts, '
                      'within its margin']
    # A plan made in flight from the column, as Mission checks one. 飞行中从通道内开始的计划。
    assert check_plan([GoTo(0.0, 0.0, 3.0), Scan('x'), ReturnHome()], column,
                      initial=(0.0, 0.0, 8.0)).ok


def test_what_stands_inside_the_open_column_keeps_its_margin_there():
    """A branch seen a cell's width or more inside the column counts; one on its edge not."""
    plan = [Takeoff(6.0), Scan('look round'), ReturnHome()]
    column = {'column_radius': 2.5, 'column_body': 1.75}
    assert check_plan(plan, Limits(no_fly=(_crown(2.1, -0.75),), **column)).ok
    errors = check_plan(plan, Limits(no_fly=(_crown(1.9, -0.75),), **column)).errors
    assert any('within 3.0 m of no-fly box crown' in e for e in errors)
    # Any other zone counts whole if it reaches in. 其他禁飞区伸进通道就整体计入。
    near = Box(north_min=1.9, north_max=6, east_min=-1, east_max=1, top=9, name='shed')
    errors = check_plan(plan, Limits(no_fly=(near,), **column)).errors
    assert any('within 2.0 m of no-fly box shed' in e for e in errors)
    far = Box(north_min=2.6, north_max=6, east_min=-1, east_max=1, top=9, name='shed')
    assert check_plan(plan, Limits(no_fly=(far,), **column)).ok


def test_the_way_home_comes_into_the_open_column_no_nearer_than_it_ends():
    """Into the column as out of it, the other way round: from the far side, not past the crown."""
    column = Limits(no_fly=(_crown(2.6, -0.75),), column_radius=2.5, column_body=1.75)
    assert check_plan([GoTo(-8.0, 0.0, 6.0), ReturnHome()], column,
                      initial=(-8.0, 0.0, 6.0)).ok
    errors = check_plan([GoTo(8.0, 0.0, 6.0), ReturnHome()], column,
                        initial=(8.0, 0.0, 6.0)).errors
    assert any('goes nearer no-fly box crown than it ends' in e for e in errors)
    # Over the crown's margin it may come from anywhere. 从树冠余量上方可以从任何方向来。
    assert check_plan([GoTo(8.0, 0.0, 12.5), ReturnHome()], column,
                      initial=(8.0, 0.0, 12.5)).ok
    errors = check_plan([GoTo(-8.0, 0.0, 6.0), GoTo(0.3, 2.0, 6.0), GoTo(0.0, 0.0, 6.0),
                         ReturnHome()], column, initial=(-8.0, 0.0, 6.0)).errors
    assert any('crown' in e for e in errors)
    # From within the crown's margin beside the column, home, away from it.
    # 从通道旁树冠的余量内回家，远离树冠。
    assert check_plan([ReturnHome()], column, initial=(1.5, 0.0, 6.0)).ok


def _chimney(prior=True, margin=4.75):
    """Return a neighbour's chimney as a site prior gives it: one cell, a tree's margin."""
    from wukong_flight.skills import HeightField
    return HeightField((5.0, 3.0), 0.5, {(0, 0): 8.9}, 'trees and the rest (site prior)',
                       margin=margin, prior=prior)      # north 5..5.5, east 3..3.5


def test_a_leg_is_along_the_path_flown_only_if_every_point_of_it_is():
    from wukong_flight.skills import along_flown
    flown = [(0.0, 0.0, 6.0), (0.0, 0.0, 12.0), (5.0, 0.04, 12.0), (10.0, 0.0, 12.0),
             (10.0, 8.0, 12.0)]
    assert along_flown(flown, (10.0, 8.0, 12.0), (10.0, 0.0, 12.0), 0.25)     # back along
    assert along_flown(flown, (10.0, 0.0, 12.0), (0.0, 0.0, 12.0), 0.25)      # straightened
    assert along_flown(flown, (7.0, 0.0, 12.0), (2.0, 0.0, 12.0), 0.25)       # part of it
    assert not along_flown(flown, (10.0, 8.0, 12.0), (0.0, 0.0, 12.0), 0.25)  # cut across
    assert not along_flown(flown, (10.0, 0.0, 12.0), (10.0, -3.0, 12.0), 0.25)   # on past it
    assert not along_flown(flown, (10.0, 0.0, 12.5), (0.0, 0.0, 12.5), 0.25)  # half a metre up
    assert not along_flown([], (0.0, 0.0, 6.0), (0.0, 0.0, 12.0), 0.25)


def test_a_prior_placed_again_does_not_close_a_leg_flown():
    """
    A margin known before the flight holds against new legs, not against legs flown.

    The owner's site prior, placed again by more of what was measured, moved a
    neighbour's chimney and grew its margin over a leg flown 4.3 m from it, and closed
    the only way home (Gazebo, 2026-12-10).
    """
    way = [GoTo(0.0, 0.0, 12.0), ReturnHome()]
    here = (10.0, 0.0, 12.0)
    flown = [(0.0, 0.0, 12.0), here]                 # out north at 12 m, 3 m from the cell
    lim = Limits(no_fly=(_chimney(),))
    errors = check_plan(way, lim, initial=here).errors
    assert any('comes within 4.75 m of no-fly box trees and the rest' in e for e in errors)
    assert check_plan(way, lim, initial=here, flown=flown).ok
    # Not a way that was not flown: 1 m east of it, or cutting a corner.
    # 没飞过的路线不行：偏东 1 米，或者抄近路。
    assert not check_plan([GoTo(0.0, 1.0, 12.0), ReturnHome()], lim, initial=(10.0, 1.0, 12.0),
                          flown=flown).ok
    corner = [(0.0, 0.0, 12.0), (10.0, 0.0, 12.0), (10.0, 6.0, 12.0)]
    assert not check_plan([GoTo(0.0, 0.0, 12.0), ReturnHome()], lim,
                          initial=(10.0, 6.0, 12.0), flown=corner).ok
    assert check_plan([GoTo(10.0, 0.0, 12.0), GoTo(0.0, 0.0, 12.0), ReturnHome()], lim,
                      initial=(10.0, 6.0, 12.0), flown=corner).ok


def test_what_was_seen_since_holds_against_a_leg_flown_its_margin_does_not():
    """
    A leg flown passes the margin of what was seen since, and never the thing itself.

    On tree_corner a neighbour's wall and the house's own, seen in pieces, were taken
    for bare crowns late in the survey: their 4.5 m covered the trail flown 1.9 m and
    3.4 m from them, no other way home was seen free, and the drone held, then flew
    that trail home without a photo (Gazebo, 2026-12-15).
    """
    way = [GoTo(0.0, 0.0, 6.0), ReturnHome()]
    here = (10.0, 0.0, 6.0)
    flown = [(0.0, 0.0, 6.0), here]                  # out north at 6 m, 3 m from the cell
    seen = Limits(no_fly=(_chimney(prior=False),))
    errors = check_plan(way, seen, initial=here).errors
    assert any('comes within 4.75 m of no-fly box trees and the rest' in e for e in errors)
    assert check_plan(way, seen, initial=here, flown=flown).ok
    # A task that looks for another way first asks with the margins kept.
    assert not check_plan(way, seen, initial=here, flown=flown, margins_on_flown=True).ok
    # Not a way that was not flown. 没飞过的路线不行。
    assert not check_plan([GoTo(0.0, 1.0, 6.0), ReturnHome()], seen, initial=(10.0, 1.0, 6.0),
                          flown=flown).ok
    # Nor through what was seen itself, measured since on the very leg (2026-11-30,
    # row_end: a corner seen only later is there). 后来在这一段上测到的东西本身不能穿过。
    from wukong_flight.skills import HeightField
    on_it = Limits(no_fly=(HeightField((5.0, -0.25), 0.5, {(0, 0): 8.9}, 'trees and the rest',
                                       margin=4.75),))
    errors = check_plan(way, on_it, initial=here, flown=flown).errors
    assert any('trees and the rest' in e for e in errors)
