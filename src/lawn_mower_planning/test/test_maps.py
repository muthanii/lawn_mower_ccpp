import pytest

from lawn_mower_planning.maps import CELL_RANGE, DEFAULT_WIDTH, lawn_by_name, random_lawn, \
    shared_lawns
from lawn_mower_planning.problem import build_problem

LAWNS = shared_lawns()


def test_names_are_unique():
    names = [lawn.name for lawn in LAWNS]
    assert len(names) == len(set(names)) == 10


@pytest.mark.parametrize('lawn', LAWNS, ids=lambda lawn: lawn.name)
def test_lawn_has_the_agreed_cell_count_and_a_usable_start(lawn):
    problem = build_problem(lawn.area, DEFAULT_WIDTH, start=lawn.start)  # raises on a bad start
    assert CELL_RANGE[0] <= problem.table.n_cells <= CELL_RANGE[1]
    assert lawn.area.is_valid


def test_random_lawns_are_reproducible():
    assert random_lawn(2).area.equals(random_lawn(2).area)
    assert not random_lawn(2).area.equals(random_lawn(3).area)


def test_lookup_by_name():
    assert lawn_by_name('garden').name == 'garden'
    with pytest.raises(KeyError, match='no lawn'):
        lawn_by_name('moon')


def test_rotated_lawns_turn_the_start_with_the_lawn():
    import math
    from shapely.geometry import Point
    from lawn_mower_planning.maps import ROTATIONS, rotate_lawn, rotated_lawns
    turned = rotated_lawns(LAWNS)
    assert len(turned) == len(LAWNS) * len(ROTATIONS) == 70
    assert len({lawn.name for lawn in turned}) == 70
    garden = rotate_lawn(lawn_by_name('garden'), 35)
    assert garden.name == 'garden_r35'
    assert garden.area.area == pytest.approx(lawn_by_name('garden').area.area)
    assert garden.area.contains(Point(garden.start[:2]))
    assert garden.start[2] == pytest.approx(math.radians(35))


@pytest.mark.parametrize('angle', [17.0, 35.0, 62.0, 90.0, 115.0, 148.0])
@pytest.mark.parametrize('lawn', LAWNS, ids=lambda lawn: lawn.name)
def test_every_rotated_lawn_builds_a_problem(lawn, angle):
    from lawn_mower_planning.maps import rotate_lawn
    turned = rotate_lawn(lawn, angle)
    problem = build_problem(turned.area, DEFAULT_WIDTH, start=turned.start)
    assert problem.table.n_cells >= 1


def test_xie_style_lawns_follow_xie_table_5():
    from lawn_mower_planning.maps import XIE_MAPS, xie_style_lawn, xie_style_lawns
    lawns = xie_style_lawns()
    assert [lawn.name for lawn in lawns] == ['xie_map1', 'xie_map2', 'xie_map3', 'xie_map4']
    for lawn, ((cols, rows), count) in zip(lawns, XIE_MAPS):
        assert lawn.area.bounds == (0, 0, cols * DEFAULT_WIDTH, rows * DEFAULT_WIDTH)
        assert len(lawn.area.interiors) == count
    assert xie_style_lawn(4).area.equals(lawns[3].area)


def test_xie_style_maps_have_several_random_layouts():
    from lawn_mower_planning.maps import XIE_MAPS, xie_style_lawns
    lawns = xie_style_lawns(3)
    assert len(lawns) == 3 * len(XIE_MAPS)
    assert [lawn.name for lawn in lawns[:3]] == ['xie_map1', 'xie_map1_l1', 'xie_map1_l2']
    assert lawns[0].area.equals(xie_style_lawns()[0].area)
    assert not lawns[0].area.equals(lawns[1].area)
    for (size, count), group in zip(XIE_MAPS, (lawns[i:i + 3] for i in range(0, len(lawns), 3))):
        for lawn in group:
            assert len(lawn.area.interiors) == count
