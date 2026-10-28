def _sift_down(values, index, size):
    while True:
        left = 2 * index + 1
        right = left + 1
        smallest = index
        if left < size and values[left] < values[smallest]:
            smallest = left
        if right < size and values[right] < values[smallest]:
            smallest = right
        if smallest == index:
            return
        values[index], values[smallest] = values[smallest], values[index]
        index = smallest


def heapify(values):
    heap = list(values)
    size = len(heap)
    for index in reversed(range(size // 2)):
        _sift_down(heap, index, size)
    return heap


def heap_sort(values):
    heap = heapify(values)
    result = []
    size = len(heap)
    while size > 0:
        result.append(heap[0])
        size -= 1
        heap[0] = heap[size]
        heap.pop()
        _sift_down(heap, 0, size)
    return result


def is_min_heap(values):
    for index in range(len(values)):
        for child in (2 * index + 1, 2 * index + 2):
            if child < len(values) and values[index] > values[child]:
                return False
    return True
