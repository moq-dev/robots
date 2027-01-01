use super::*;

#[test]
fn dimensions_and_frame_limits_are_inclusive() {
    assert!(dimensions(4096, 4096).is_ok());
    for (w, h) in [(4097, 4096), (0, 1), (1, 0), (u32::MAX, u32::MAX)] {
        assert!(dimensions(w, h).is_err());
    }
    let mut frames = MAX_FRAMES;
    for _ in 0..MAX_FRAMES {
        charge(&mut frames, 1).unwrap();
    }
    assert!(charge(&mut frames, 1).is_err());
}

#[tokio::test(start_paused = true)]
async fn strip_charges_padded_bytes_and_stops_on_cancel_or_expiry() {
    let capture = Capture {
        cancel: CancellationToken::new(),
        deadline: Instant::now() + crate::MAX_DDS_RPC_WAIT,
    };
    let image = image::DynamicImage::new_rgb8(32, 32);
    for format in [image::ImageFormat::Png, image::ImageFormat::Jpeg] {
        let mut original = std::io::Cursor::new(vec![]);
        image.write_to(&mut original, format).unwrap();
        let expected = base64::engine::general_purpose::STANDARD.encode(original.into_inner());
        let mut budget = expected.len() * 2 - 1;
        assert_eq!(
            capture.encode(&image, format, &mut budget).unwrap(),
            expected
        );
        assert_eq!(budget, expected.len() - 1);
        assert!(capture.encode(&image, format, &mut budget).is_err());
    }
    capture.check().unwrap();
    capture.cancel.cancel();
    assert!(capture.check().is_err());
    let active = Capture {
        cancel: CancellationToken::new(),
        deadline: capture.deadline,
    };
    tokio::time::advance(crate::MAX_DDS_RPC_WAIT).await;
    assert!(active.check().is_err());
}
