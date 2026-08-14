// --- ToFセンサーマウント（穴位置+1mm、窓上下+2mm、M3固定） ---
$fn = 60;

// ▼ センサー寸法（実測に合わせて調整可能）
pcb_w = 25.0;     // 基板幅
pcb_h = 10.0;     // 基板高さ

// ▼ マウント設定
thick = 3.0;
lift_z = 10.0;
pcb_screw_r = 1.7;   // M3ネジ用（直径3mm）

// ▼ ネジ穴位置（基板端から2.5mm内側）
hole_offset_x = pcb_w/2 - 2.5;
hole_offset_z = lift_z + pcb_h/2;

// ▼ 中央窓サイズ（上下に2mmずつ拡大）
window_margin_x = 5.0;  
window_margin_z = 2.5;  
window_w = pcb_w - window_margin_x * 2;
window_h = pcb_h - window_margin_z * 2 + 4.0;   // ★上下+2mmずつ拡大

// ▼ ベースプレート（HC-SR04と完全共通）
base_len = 25.0;
base_pcb_w = 1.77 * 25.4;
base_w = base_pcb_w + 4;
base_hole_offset = base_pcb_w/2 - 5;
base_hole_r = 1.7;

union() {

    // 1. 上部センサーマウント（中央窓＋M3固定穴）
    difference() {
        // 幅広パネル
        translate([-base_w/2, 0, 0])
            cube([base_w, thick, pcb_h + lift_z + 2]);

        // ★中央窓（上下に+2mm拡大）
        translate([-window_w/2, -1, lift_z + window_margin_z - 2.0])
            cube([window_w, thick + 2, window_h]);

        // ★左右1点ずつのM3ネジ穴（1mm外側へ拡大）
        for (x = [-hole_offset_x, hole_offset_x]) {
            translate([x, -1, hole_offset_z])
                rotate([-90, 0, 0])
                    cylinder(h = thick + 2, r = pcb_screw_r);
        }
    }

    // 2. ベースプレート（HC-SR04と完全互換）
    difference() {
        translate([-base_w/2, -base_len + thick, 0])
            cube([base_w, base_len, thick]);

        // M3 ネジ穴（HC-SR04と同じ位置）
        translate([-base_hole_offset, -base_len/2 + thick, -1])
            cylinder(h = thick + 2, r = base_hole_r);

        translate([ base_hole_offset, -base_len/2 + thick, -1])
            cylinder(h = thick + 2, r = base_hole_r);
    }
}