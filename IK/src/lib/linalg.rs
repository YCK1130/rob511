pub type Matrix = Vec<Vec<f64>>;

const JACOBI_SWEEPS: usize = 64;
const RELATIVE_EIGEN_FLOOR: f64 = 1e-12;

pub fn column_dots(columns: &[Vec<f64>], vector: &[f64]) -> Vec<f64> {
    columns.iter().map(|column| dot(column, vector)).collect()
}

pub fn column_gram(columns: &[Vec<f64>], width: usize) -> Matrix {
    let mut out = vec![vec![0.0; width]; width];
    for column in columns {
        for r in 0..width {
            for c in 0..width {
                out[r][c] += column[r] * column[c];
            }
        }
    }
    out
}

pub fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

pub fn add_to_diagonal(mut matrix: Matrix, amount: f64) -> Matrix {
    for (index, row) in matrix.iter_mut().enumerate() {
        row[index] += amount;
    }
    matrix
}

pub fn symmetric_eigen(mut a: Matrix) -> (Vec<f64>, Matrix) {
    let n = a.len();
    let mut v: Matrix = (0..n).map(|r| (0..n).map(|c| if r == c { 1.0 } else { 0.0 }).collect()).collect();
    for _ in 0..JACOBI_SWEEPS {
        if off_diagonal_is_zero(&a) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                rotate_away(&mut a, &mut v, p, q);
            }
        }
    }
    ((0..n).map(|index| a[index][index]).collect(), v)
}

fn off_diagonal_is_zero(a: &Matrix) -> bool {
    let n = a.len();
    let mut off = 0.0;
    let mut total = 0.0;
    for r in 0..n {
        for c in 0..n {
            let square = a[r][c] * a[r][c];
            total += square;
            if r != c {
                off += square;
            }
        }
    }
    off <= total * 1e-32
}

fn rotate_away(a: &mut Matrix, v: &mut Matrix, p: usize, q: usize) {
    if a[p][q] == 0.0 {
        return;
    }
    let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
    let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
    let c = 1.0 / (t * t + 1.0).sqrt();
    let s = t * c;
    let n = a.len();
    for k in 0..n {
        let (akp, akq) = (a[k][p], a[k][q]);
        a[k][p] = c * akp - s * akq;
        a[k][q] = s * akp + c * akq;
    }
    for k in 0..n {
        let (apk, aqk) = (a[p][k], a[q][k]);
        a[p][k] = c * apk - s * aqk;
        a[q][k] = s * apk + c * aqk;
    }
    for row in v.iter_mut() {
        let (vkp, vkq) = (row[p], row[q]);
        row[p] = c * vkp - s * vkq;
        row[q] = s * vkp + c * vkq;
    }
}

pub fn pseudo_solve(matrix: Matrix, rhs: &[f64]) -> Vec<f64> {
    let n = rhs.len();
    let (eigenvalues, vectors) = symmetric_eigen(matrix);
    let largest = eigenvalues.iter().fold(0.0_f64, |max, value| max.max(value.abs()));
    let floor = largest * RELATIVE_EIGEN_FLOOR;
    let mut out = vec![0.0; n];
    for (k, &eigenvalue) in eigenvalues.iter().enumerate() {
        if eigenvalue.abs() <= floor || eigenvalue == 0.0 {
            continue;
        }
        let projection: f64 = (0..n).map(|r| vectors[r][k] * rhs[r]).sum::<f64>() / eigenvalue;
        for r in 0..n {
            out[r] += projection * vectors[r][k];
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn multiply(matrix: &Matrix, vector: &[f64]) -> Vec<f64> {
        matrix.iter().map(|row| dot(row, vector)).collect()
    }

    fn assert_close(actual: &[f64], expected: &[f64]) {
        assert_eq!(actual.len(), expected.len());
        for (a, e) in actual.iter().zip(expected) {
            assert!((a - e).abs() < 1e-10, "{actual:?} != {expected:?}");
        }
    }

    #[test]
    fn regular_systems_are_solved_exactly() {
        let matrix = vec![vec![4.0, 1.0, 0.5], vec![1.0, 3.0, -0.2], vec![0.5, -0.2, 2.0]];
        let expected = [0.3, -1.2, 2.5];
        assert_close(&pseudo_solve(matrix.clone(), &multiply(&matrix, &expected)), &expected);
    }

    #[test]
    fn singular_directions_are_dropped_like_a_pseudoinverse() {
        let matrix = vec![vec![2.0, 1.0, 0.0], vec![1.0, 2.0, 0.0], vec![0.0, 0.0, 0.0]];
        assert_close(&pseudo_solve(matrix, &[3.0, 3.0, 7.0]), &[1.0, 1.0, 0.0]);
        assert_close(&pseudo_solve(vec![vec![0.0; 2]; 2], &[1.0, 2.0]), &[0.0, 0.0]);
    }

    #[test]
    fn eigen_decomposition_reconstructs_the_matrix() {
        let matrix = vec![
            vec![5.0, 1.0, 0.2, -0.3, 0.0, 0.1],
            vec![1.0, 4.0, 0.7, 0.0, 0.2, 0.0],
            vec![0.2, 0.7, 3.0, 0.4, 0.0, -0.6],
            vec![-0.3, 0.0, 0.4, 2.0, 0.9, 0.0],
            vec![0.0, 0.2, 0.0, 0.9, 1.5, 0.3],
            vec![0.1, 0.0, -0.6, 0.0, 0.3, 1.0],
        ];
        let (values, vectors) = symmetric_eigen(matrix.clone());
        for r in 0..6 {
            for c in 0..6 {
                let rebuilt: f64 = (0..6).map(|k| vectors[r][k] * values[k] * vectors[c][k]).sum();
                assert!((rebuilt - matrix[r][c]).abs() < 1e-12);
            }
        }
    }
}
