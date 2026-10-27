import support
from astar_project.heap import heap_sort, heapify, is_min_heap


def test_heapify_builds_min_heap_preserving_values():
    for values in ([3.0, 1.0, 2.0], [3.0, 1.0, 2.0, 5.0, -1.0, 1.0], [5.0, 5.0, 5.0, -1.0, -1.0, 0.0], [7.0], []):
        heap = heapify(values)
        assert is_min_heap(heap), (values, heap)
        assert sorted(heap) == sorted(values), (values, heap)
    descending = [float(value) for value in range(100, 0, -1)]
    heap = heapify(descending)
    assert heap[0] == 1.0 and is_min_heap(heap), heap
    assert descending[0] == 100.0, "heapify must not reorder its input in place"


def test_heap_sort_orders_negatives_fractions_duplicates_and_empty():
    assert heap_sort([3.0, 1.0, 2.0, -5.5, 0.0, 2.0]) == [-5.5, 0.0, 1.0, 2.0, 2.0, 3.0]
    assert heap_sort([3.5, -2.25, 0.0, -100.1, 42.42, -0.001]) == [-100.1, -2.25, -0.001, 0.0, 3.5, 42.42]
    assert heap_sort([4.0] * 20) == [4.0] * 20
    assert heap_sort([]) == []
    numbers = support.xorshift32(0xDEADBEEF)
    values = [((next(numbers) % 20001) - 10000) / 7.0 for _ in range(3000)]
    assert heap_sort(values) == sorted(values)
