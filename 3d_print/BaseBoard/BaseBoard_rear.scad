// =======================================
// TT-02 Plate Mod (Front Joint, Rear Flat)
// =======================================

$fn = 60;

// 基本サイズ
plate_w = 110;
plate_l = 120;
thickness = 3.0;     // 基本の厚み
overlap_l = 10.0;    // 重なり部分の長さ（10mm）
half_thick = 1.5;    // 重なり部分の厚み（1.5mm）

// ボディポスト穴 (7mm)
post_d = 7.0;
post_x = 65.0;
post_y = 60.0;
center_x = plate_w / 2;

// ダボ穴設定（前側のジョイント用）
hole_d  = 3.0;       // 連結用の3mm穴
dowel_offset = 20.0;

// ---------- メイン処理 ----------
difference() {
    // 1. プレート本体 (3.0mm厚 / 角丸なし)
    cube([plate_w, plate_l, thickness]);

    // 2. ボディポスト穴 (9mm)
    translate([center_x - post_x/2, post_y, -1])
        cylinder(h = thickness + 2, d = post_d);
    translate([center_x + post_x/2, post_y, -1])
        cylinder(h = thickness + 2, d = post_d);

    // 3. 前側（Y=0側）の重なり部分を削る
    // Z=1.5〜3.0を削り、Z=0〜1.5を残す（受け側）
    translate([-1, -1, half_thick])
        cube([plate_w + 2, overlap_l + 1, half_thick + 1]);

    // 4. 前側（Y=0側）の連結用穴 (3mm)
    // Z=0〜1.5の残った部分に穴を貫通させる
    translate([dowel_offset, overlap_l/2, -1]) 
        cylinder(h = half_thick + 2, d = hole_d);
    translate([plate_w - dowel_offset, overlap_l/2, -1]) 
        cylinder(h = half_thick + 2, d = hole_d);

    // ※後ろ側（Y=110側）の加工はすべて削除しました
    // これにより、後方はシンプルな3.0mmのフラットな板になります
}