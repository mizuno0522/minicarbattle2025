// =======================================
// middle.scad（中央パーツ：前後ジョイント）
// 前後の重なり部分を1.5mm厚に修正
// =======================================

$fn = 60;

// ---------- パラメータ ----------
plate_w = 110;
plate_l = 150;
thickness = 3.0;
overlap_l = 10.0;    // 重なり部分の長さ（10mm）
half_thick = 1.5;    // 重なり部分の厚み（1.5mm）

// ダボ穴（メス）設定
hole_d  = 3.0;       // 連結用の3mm穴
dowel_offset = 20.0; // 左右位置

// ---------- 中央パーツ本体 ----------
difference() {
    // 1. 板本体（厚さ3.0mm）
    cube([plate_w, plate_l, thickness]);

    // 2. 前側（Y=0側）の重なり部分を削る
    // Z=1.5〜3.0を削り、Z=0〜1.5を残す
    translate([-1, -1, half_thick])
        cube([plate_w + 2, overlap_l + 1, half_thick + 1]);

    // 3. 後ろ側（Y=110側）の重なり部分を削る
    // Z=1.5〜3.0を削り、Z=0〜1.5を残す
    translate([-1, plate_l - overlap_l, half_thick])
        cube([plate_w + 2, overlap_l + 1, half_thick + 1]);

    // 4. 前側の連結用穴 (3mm)
    translate([dowel_offset, overlap_l/2, -1]) 
        cylinder(h = half_thick + 2, d = hole_d);
    translate([plate_w - dowel_offset, overlap_l/2, -1]) 
        cylinder(h = half_thick + 2, d = hole_d);

    // 5. 後ろ側の連結用穴 (3mm)
    translate([dowel_offset, plate_l - (overlap_l/2), -1]) 
        cylinder(h = half_thick + 2, d = hole_d);
    translate([plate_w - dowel_offset, plate_l - (overlap_l/2), -1]) 
        cylinder(h = half_thick + 2, d = hole_d);
}