//! Converts camera images to the I420 frames that the encoder takes.

/// Returns the width and height to encode a `cols` x `rows` camera image at.  `half` halves both
/// first.  Then they are rounded down to even numbers, which I420 needs.
pub fn stream_size(cols: u32, rows: u32, half: bool) -> (u32, u32) {
    let (width, height) = if half {
        (cols / 2, rows / 2)
    } else {
        (cols, rows)
    };
    (width & !1, height & !1)
}

/// Converts a camera image to an I420 frame of [`stream_size()`], and returns that size.
///
/// `gray` is the brightness, as `cols` x `rows` bytes with no padding between rows.  It becomes the
/// Y plane.  `chroma` is a color camera's U and V planes.  Each has half as many columns and rows,
/// rounded up, also with no padding.  Without `chroma`, the frame's chroma is neutral, so it is
/// gray.
///
/// `half` averages each 2x2 block of every plane.  Otherwise the planes are copied.  Either way,
/// any extra row or column is cropped.  The result replaces the contents of `out`.
///
/// # Panics
///
/// If `gray` or a chroma plane is smaller than its size above.
pub fn to_i420(
    gray: &[u8],
    chroma: Option<(&[u8], &[u8])>,
    cols: u32,
    rows: u32,
    half: bool,
    out: &mut Vec<u8>,
) -> (u32, u32) {
    let (cols, rows) = (cols as usize, rows as usize);
    assert!(
        gray.len() >= cols * rows,
        "{} bytes for a {cols}x{rows} image",
        gray.len()
    );
    let (width, height) = stream_size(cols as u32, rows as u32, half);
    let (w, h) = (width as usize, height as usize);
    let luma = w * h;
    out.clear();
    out.resize(luma + 2 * (w / 2) * (h / 2), 128);

    // The Y plane.
    let y = &mut out[..luma];
    if half {
        for (out_row, y_row) in y.chunks_exact_mut(w).enumerate() {
            let top = &gray[2 * out_row * cols..][..2 * w];
            let bottom = &gray[(2 * out_row + 1) * cols..][..2 * w];
            for (x, pixel) in y_row.iter_mut().enumerate() {
                let sum = top[2 * x] as u16
                    + top[2 * x + 1] as u16
                    + bottom[2 * x] as u16
                    + bottom[2 * x + 1] as u16;
                // Adding 2 rounds to the nearest, instead of down.
                *pixel = ((sum + 2) / 4) as u8;
            }
        }
    } else {
        for (row, y_row) in y.chunks_exact_mut(w).enumerate() {
            y_row.copy_from_slice(&gray[row * cols..][..w]);
        }
    }

    // The U and V planes.  Without chroma, they keep the neutral 128 from above.
    if let Some((u, v)) = chroma {
        let (in_cols, in_rows) = (cols.div_ceil(2), rows.div_ceil(2));
        for plane in [u, v] {
            assert!(
                plane.len() >= in_cols * in_rows,
                "{} bytes for a {in_cols}x{in_rows} chroma plane",
                plane.len()
            );
        }
        let (cw, ch) = (w / 2, h / 2);
        let (out_u, out_v) = out[luma..].split_at_mut(cw * ch);
        for (plane, plane_out) in [(u, out_u), (v, out_v)] {
            for (out_row, row_out) in plane_out.chunks_exact_mut(cw).enumerate() {
                if half {
                    let top = &plane[2 * out_row * in_cols..][..2 * cw];
                    let bottom = &plane[(2 * out_row + 1) * in_cols..][..2 * cw];
                    for (x, pixel) in row_out.iter_mut().enumerate() {
                        let sum = top[2 * x] as u16
                            + top[2 * x + 1] as u16
                            + bottom[2 * x] as u16
                            + bottom[2 * x + 1] as u16;
                        *pixel = ((sum + 2) / 4) as u8;
                    }
                } else {
                    row_out.copy_from_slice(&plane[out_row * in_cols..][..cw]);
                }
            }
        }
    }
    (width, height)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_size_copies_luma_and_greys_chroma() {
        let gray: Vec<u8> = (0..4 * 2).map(|i| i as u8 * 10).collect();
        let mut out = Vec::new();
        assert_eq!(to_i420(&gray, None, 4, 2, false, &mut out), (4, 2));
        assert_eq!(&out[..8], &gray[..]);
        // 2x1 of U, then 2x1 of V.
        assert_eq!(&out[8..], &[128, 128, 128, 128]);
    }

    #[test]
    fn half_size_averages_each_block() {
        #[rustfmt::skip]
        let gray = [
            0, 4, 100, 100,
            8, 4, 200, 200,
        ];
        let mut out = Vec::new();
        assert_eq!(to_i420(&gray, None, 4, 2, true, &mut out), (2, 0));
        // Half of 4x2 is 2x1.  The odd height rounds down to 0, so the frame is empty.
        assert!(out.is_empty());

        #[rustfmt::skip]
        let gray = [
            0, 4,   100, 100,  1, 1,  9, 9,
            8, 4,   200, 200,  1, 2,  9, 9,
            10, 10, 20, 20,    3, 3,  0, 255,
            10, 10, 20, 21,    3, 3,  0, 255,
        ];
        assert_eq!(to_i420(&gray, None, 8, 4, true, &mut out), (4, 2));
        // In order, the averages are 4, 150, 1.25 (rounds to 1), 9, 10, 20.25 (rounds to 20), 3 and
        // 127.5 (rounds to 128).
        assert_eq!(&out[..8], &[4, 150, 1, 9, 10, 20, 3, 128]);
        assert_eq!(&out[8..], &[128; 4]);
    }

    #[test]
    fn odd_sizes_drop_the_last_row_and_column() {
        let gray: Vec<u8> = (0..5 * 3).map(|i| i as u8).collect();
        let mut out = Vec::new();
        assert_eq!(to_i420(&gray, None, 5, 3, false, &mut out), (4, 2));
        assert_eq!(&out[..8], &[0, 1, 2, 3, 5, 6, 7, 8]);
        assert_eq!(stream_size(1600, 1304, true), (800, 652));
        assert_eq!(stream_size(1280, 800, false), (1280, 800));
    }

    #[test]
    fn full_size_copies_the_chroma() {
        let gray = [0u8; 4 * 2];
        let u = [10, 20];
        let v = [30, 40];
        let mut out = Vec::new();
        assert_eq!(
            to_i420(&gray, Some((&u, &v)), 4, 2, false, &mut out),
            (4, 2)
        );
        assert_eq!(&out[8..], &[10, 20, 30, 40]);

        // An odd size crops the chroma's last row and column too.
        let gray = [0u8; 5 * 5];
        #[rustfmt::skip]
        let u = [
            1, 2, 3,
            4, 5, 6,
            7, 8, 9,
        ];
        let v = [100; 9];
        assert_eq!(
            to_i420(&gray, Some((&u, &v)), 5, 5, false, &mut out),
            (4, 4)
        );
        assert_eq!(&out[16..], &[1, 2, 4, 5, 100, 100, 100, 100]);
    }

    #[test]
    fn half_size_averages_the_chroma() {
        let gray = [0u8; 8 * 4];
        #[rustfmt::skip]
        let u = [
            0, 4, 100, 100,
            8, 4, 200, 201,
        ];
        let v = [7; 8];
        let mut out = Vec::new();
        assert_eq!(to_i420(&gray, Some((&u, &v)), 8, 4, true, &mut out), (4, 2));
        assert_eq!(&out[8..], &[4, 150, 7, 7]);
    }
}
