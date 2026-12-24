//! Compact translucent corner HUD pill rasterized directly onto 1920x1080 RGBA8 video frames.

#[derive(Clone, Debug)]
pub struct CornerCaption {
    pub dot_rgb: [u8; 3],
    pub title: String,
    pub subtitle: String,
}

impl Default for CornerCaption {
    fn default() -> Self {
        Self {
            dot_rgb: [90, 195, 255],
            title: String::new(),
            subtitle: String::new(),
        }
    }
}

/// Composite a small, tasteful corner caption pill at the bottom-left of an RGBA8 frame.
pub fn draw_corner_caption(frame: &mut [u8], width: u32, height: u32, cap: &CornerCaption) {
    if cap.title.is_empty() && cap.subtitle.is_empty() {
        return;
    }
    let scale_title = 2i32;
    let scale_sub = 2i32;
    let pad_x = 18i32;
    let pad_y = 14i32;
    let dot_space = 24i32;
    let char_w = 6 * scale_title;
    let sub_w = 6 * scale_sub;
    let text_w = (cap.title.len() as i32 * char_w).max(cap.subtitle.len() as i32 * sub_w);
    let box_w = (pad_x * 2 + dot_space + text_w + 8).min(width as i32 - 72);
    let box_h = if cap.subtitle.is_empty() {
        pad_y * 2 + 7 * scale_title
    } else {
        pad_y * 2 + 7 * scale_title + 10 + 7 * scale_sub
    };
    let x0 = 36i32;
    let y0 = height as i32 - 36 - box_h;
    let radius = 10i32;

    draw_rounded_rect(
        frame,
        width,
        height,
        x0,
        y0,
        box_w,
        box_h,
        radius,
        [11, 15, 22, 204],
    );
    draw_rounded_border(
        frame,
        width,
        height,
        x0,
        y0,
        box_w,
        box_h,
        radius,
        [255, 255, 255, 42],
    );

    // Status indicator dot on the left of the title line.
    let dot_cx = x0 + pad_x + 6;
    let dot_cy = y0 + pad_y + (7 * scale_title) / 2;
    draw_filled_circle(frame, width, height, dot_cx, dot_cy, 6, cap.dot_rgb);

    let tx = x0 + pad_x + dot_space;
    let ty = y0 + pad_y;
    draw_text(
        frame,
        width,
        height,
        tx,
        ty,
        scale_title,
        &cap.title,
        [242, 246, 252],
    );
    if !cap.subtitle.is_empty() {
        draw_text(
            frame,
            width,
            height,
            tx,
            ty + 7 * scale_title + 10,
            scale_sub,
            &cap.subtitle,
            [176, 190, 206],
        );
    }
}

#[inline]
fn blend_px(frame: &mut [u8], width: u32, height: u32, x: i32, y: i32, rgba: [u8; 4]) {
    if x < 0 || y < 0 || x >= width as i32 || y >= height as i32 {
        return;
    }
    let idx = ((y as u32 * width + x as u32) * 4) as usize;
    let a = rgba[3] as u32;
    let inv = 255 - a;
    frame[idx] = ((rgba[0] as u32 * a + frame[idx] as u32 * inv) / 255) as u8;
    frame[idx + 1] = ((rgba[1] as u32 * a + frame[idx + 1] as u32 * inv) / 255) as u8;
    frame[idx + 2] = ((rgba[2] as u32 * a + frame[idx + 2] as u32 * inv) / 255) as u8;
    frame[idx + 3] = 255;
}

fn rounded_sdf(px: f32, py: f32, cx: f32, cy: f32, hw: f32, hh: f32, r: f32) -> f32 {
    let qx = (px - cx).abs() - (hw - r);
    let qy = (py - cy).abs() - (hh - r);
    let ox = qx.max(0.0);
    let oy = qy.max(0.0);
    ox.hypot(oy) + qx.max(qy).min(0.0) - r
}

fn draw_rounded_rect(
    frame: &mut [u8],
    w: u32,
    h: u32,
    x0: i32,
    y0: i32,
    bw: i32,
    bh: i32,
    r: i32,
    rgba: [u8; 4],
) {
    let cx = x0 as f32 + bw as f32 * 0.5;
    let cy = y0 as f32 + bh as f32 * 0.5;
    let hw = bw as f32 * 0.5;
    let hh = bh as f32 * 0.5;
    let rf = r as f32;
    for y in y0..(y0 + bh) {
        for x in x0..(x0 + bw) {
            let d = rounded_sdf(x as f32 + 0.5, y as f32 + 0.5, cx, cy, hw, hh, rf);
            if d < 0.5 {
                let cov = (0.5 - d).clamp(0.0, 1.0);
                let a = (rgba[3] as f32 * cov) as u8;
                blend_px(frame, w, h, x, y, [rgba[0], rgba[1], rgba[2], a]);
            }
        }
    }
}

fn draw_rounded_border(
    frame: &mut [u8],
    w: u32,
    h: u32,
    x0: i32,
    y0: i32,
    bw: i32,
    bh: i32,
    r: i32,
    rgba: [u8; 4],
) {
    let cx = x0 as f32 + bw as f32 * 0.5;
    let cy = y0 as f32 + bh as f32 * 0.5;
    let hw = bw as f32 * 0.5;
    let hh = bh as f32 * 0.5;
    let rf = r as f32;
    for y in y0..(y0 + bh) {
        for x in x0..(x0 + bw) {
            let d = rounded_sdf(x as f32 + 0.5, y as f32 + 0.5, cx, cy, hw, hh, rf);
            if d > -1.5 && d < 0.5 {
                let cov = (1.0 - (d + 0.5).abs()).clamp(0.0, 1.0);
                let a = (rgba[3] as f32 * cov) as u8;
                blend_px(frame, w, h, x, y, [rgba[0], rgba[1], rgba[2], a]);
            }
        }
    }
}

fn draw_filled_circle(frame: &mut [u8], w: u32, h: u32, cx: i32, cy: i32, r: i32, rgb: [u8; 3]) {
    for dy in -(r + 2)..=(r + 2) {
        for dx in -(r + 2)..=(r + 2) {
            let dist = ((dx * dx + dy * dy) as f32).sqrt();
            if dist < r as f32 + 0.6 {
                let cov = (r as f32 + 0.6 - dist).clamp(0.0, 1.0);
                blend_px(
                    frame,
                    w,
                    h,
                    cx + dx,
                    cy + dy,
                    [rgb[0], rgb[1], rgb[2], (cov * 255.0) as u8],
                );
            }
        }
    }
}

fn draw_text(
    frame: &mut [u8],
    w: u32,
    h: u32,
    x0: i32,
    y0: i32,
    scale: i32,
    text: &str,
    rgb: [u8; 3],
) {
    let mut cx = x0;
    for ch in text.chars() {
        let g = glyph_5x7(ch.to_ascii_uppercase());
        for (row, &bits) in g.iter().enumerate() {
            for col in 0..5 {
                if (bits >> (4 - col)) & 1 != 0 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            blend_px(
                                frame,
                                w,
                                h,
                                cx + col * scale + sx,
                                y0 + row as i32 * scale + sy,
                                [rgb[0], rgb[1], rgb[2], 245],
                            );
                        }
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x08],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '%' => [0x19, 0x1A, 0x02, 0x04, 0x08, 0x0B, 0x13],
        '|' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '#' => [0x0A, 0x1F, 0x0A, 0x0A, 0x1F, 0x0A, 0x00],
        '>' => [0x10, 0x08, 0x04, 0x02, 0x04, 0x08, 0x10],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '\'' => [0x04, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00],
        _ => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    }
}
