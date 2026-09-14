/// Restores the min-heap property for the subtree rooted at `i`, within `a[..n]`.
fn sift_down(a: &mut [f64], mut i: usize, n: usize) {
    loop {
        let l = 2 * i + 1;
        let r = 2 * i + 2;
        let mut smallest = i;
        if l < n && a[l] < a[smallest] {
            smallest = l;
        }
        if r < n && a[r] < a[smallest] {
            smallest = r;
        }
        if smallest == i {
            break;
        }
        a.swap(i, smallest);
        i = smallest;
    }
}

/// Builds a binary min-heap in place (Floyd's build-heap) and returns it.
pub fn heapify(mut values: Vec<f64>) -> Vec<f64> {
    let n = values.len();
    if n >= 2 {
        for i in (0..n / 2).rev() {
            sift_down(&mut values, i, n);
        }
    }
    values
}

/// Ascending sort via repeated extract-min from a min-heap.
pub fn heap_sort(values: Vec<f64>) -> Vec<f64> {
    let mut heap = heapify(values);
    let mut result = Vec::with_capacity(heap.len());
    let mut n = heap.len();
    while n > 0 {
        result.push(heap[0]);
        n -= 1;
        heap[0] = heap[n];
        heap.truncate(n);
        sift_down(&mut heap, 0, n);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_min_heap(a: &[f64]) -> bool {
        for i in 0..a.len() {
            let l = 2 * i + 1;
            let r = 2 * i + 2;
            if l < a.len() && a[i] > a[l] {
                return false;
            }
            if r < a.len() && a[i] > a[r] {
                return false;
            }
        }
        true
    }

    #[test]
    fn heapify_produces_valid_heap() {
        let v = vec![3.0, 1.0, 2.0, 5.0, -1.0, 1.0];
        let h = heapify(v.clone());
        assert!(is_min_heap(&h));
        let mut sorted_in = v.clone();
        let mut sorted_out = h.clone();
        sorted_in.sort_by(|a, b| a.partial_cmp(b).unwrap());
        sorted_out.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(sorted_in, sorted_out);
    }

    #[test]
    fn heapify_empty() {
        assert_eq!(heapify(vec![]), Vec::<f64>::new());
    }

    #[test]
    fn heap_sort_ascending() {
        assert_eq!(
            heap_sort(vec![3.0, 1.0, 2.0, -5.5, 0.0, 2.0]),
            vec![-5.5, 0.0, 1.0, 2.0, 2.0, 3.0]
        );
    }

    #[test]
    fn heap_sort_empty() {
        assert_eq!(heap_sort(vec![]), Vec::<f64>::new());
    }
}
