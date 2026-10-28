import support
from rosbridge_client import Rosbridge


def test_heap_sort_service_sorts_large_random_input():
    numbers = support.xorshift32(0x9E3779B9)
    values = [(next(numbers) / 0xFFFFFFFF) * 2e6 - 1e6 for _ in range(20000)]
    with Rosbridge() as ros:
        example = ros.call_service("/heap_sort", {"numbers": [3, 1, 2]})
        reply = ros.call_service("/heap_sort", {"numbers": values}, timeout=20)
        empty = ros.call_service("/heap_sort", {"numbers": []})
    assert example["result"] is True and example["values"]["sorted"] == [1, 2, 3], example
    assert example["op"] == "service_response" and example["service"] == "/heap_sort", example
    assert reply["result"] is True, reply["status"]
    assert reply["values"]["sorted"] == sorted(values)
    assert empty["result"] is True and empty["values"]["sorted"] == [], empty


def test_heapify_service_and_input_validation():
    with Rosbridge() as ros:
        heap = ros.call_service("/heapify", {"values": [5, 5, 5, -1, -1, 0, 3.5]})
        missing = ros.call_service("/heapify", {})
        mixed = ros.call_service("/heap_sort", {"numbers": [1, True, 2]})
        text = ros.call_service("/heapify", {"values": [1, "oops"]})
        alive = ros.call_service("/heap_sort", {"numbers": [1]})
    assert heap["result"] is True, heap
    values = heap["values"]["heap"]
    assert sorted(values) == [-1, -1, 0, 3.5, 5, 5, 5], values
    assert all(values[index] <= values[child] for index in range(len(values))
               for child in (2 * index + 1, 2 * index + 2) if child < len(values)), values
    for failure in (missing, mixed, text):
        assert failure["result"] is False and failure["status"], failure
    assert alive["result"] is True and alive["values"]["sorted"] == [1], alive
