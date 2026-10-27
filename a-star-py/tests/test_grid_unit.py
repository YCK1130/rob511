import support
from astar_project.grid import OccupancyGrid


def test_free_cells_are_zero_to_49_and_out_of_bounds_is_blocked():
    grid = OccupancyGrid.from_message(support.map_message(1.0, 4, 1, 0.0, 0.0, [-1, 0, 49, 50]))
    assert [grid.is_free(x, 0) for x in range(4)] == [False, True, True, False]
    open_grid = OccupancyGrid.from_message(support.map_message(1.0, 2, 2, 0.0, 0.0, [0, 0, 0, 0]))
    for cell in [(-1, 0), (0, -1), (2, 0), (0, 2), (1000, 1000), (-1000, -1000)]:
        assert not open_grid.is_free(*cell), cell
    row_major = OccupancyGrid.from_message(support.map_message(1.0, 3, 2, 0.0, 0.0, [0, 0, 0, 100, 0, 0]))
    assert not row_major.is_free(0, 1) and row_major.is_free(1, 0), "cell (x, y) is data[y * width + x]"


def test_world_and_cell_coordinates_follow_floor_and_center_rules():
    grid = OccupancyGrid.from_message(support.map_message(0.5, 5, 5, -1.0, -1.0, [0] * 25))
    assert grid.world_to_cell(-0.75, -0.75) == (0, 0)
    assert grid.world_to_cell(0.75, 0.75) == (3, 3)
    assert grid.world_to_cell(-1.0, -1.0) == (0, 0)
    assert grid.world_to_cell(-0.5, -0.5) == (1, 1)
    assert grid.world_to_cell(-1.01, 0.0) == (-1, 2)
    assert grid.cell_to_world(0, 0) == (-0.75, -0.75)
    assert grid.cell_to_world(3, 3) == (0.75, 0.75)
    odd = OccupancyGrid.from_message(support.map_message(0.37, 10, 10, -2.1, 5.3, [0] * 100))
    for x in range(10):
        for y in range(10):
            assert odd.world_to_cell(*odd.cell_to_world(x, y)) == (x, y), (x, y)


def test_malformed_grid_messages_are_rejected():
    assert OccupancyGrid.from_message({}) is None
    assert OccupancyGrid.from_message({"info": {}}) is None
    assert OccupancyGrid.from_message(support.map_message(1.0, 2, 2, 0.0, 0.0, [0, 0, 0])) is None
    assert OccupancyGrid.from_message(support.map_message("1", 2, 2, 0.0, 0.0, [0] * 4)) is None
    empty = OccupancyGrid.from_message(support.map_message(1.0, 0, 0, 0.0, 0.0, []))
    assert empty is not None and not empty.is_free(0, 0)
