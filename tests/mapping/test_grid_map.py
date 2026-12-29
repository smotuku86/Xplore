"""Tests for `GridMap`, the storage behind a drone's map."""

import numpy as np

from xplore.mapping import FREE, OCCUPIED, UNKNOWN, GridMap


def test_starts_empty():
    grid = GridMap(0.2)
    assert grid.cells.size == 0
    assert grid.get_cells(3, 4).tolist() == [UNKNOWN]


def test_values_survive_growing_in_every_direction():
    grid = GridMap(0.2)
    cells = [(5, 5), (90, 5), (5, 130), (-40, 5), (5, -70)]
    for i, cell in enumerate(cells):
        grid.set_cells(*cell, OCCUPIED if i % 2 else FREE)
    for i, cell in enumerate(cells):
        assert grid.get_cells(*cell).tolist() == [OCCUPIED if i % 2 else FREE]
    assert (grid.cells != UNKNOWN).sum() == len(cells)


def test_only_covers_the_area_seen():
    grid = GridMap(0.2)
    grid.set_cells(500, 500, FREE)
    assert grid.cells.size <= 40 * 40


def test_to_cell():
    grid = GridMap(0.5)
    assert grid.to_cell(1.2, 0.3) == (0, 2)
    rows, cols = grid.to_cell(np.array([0.1, -0.1]), np.array([0.6, 0.6]))
    assert rows.tolist() == [1, 1] and cols.tolist() == [0, -1]
