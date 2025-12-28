// --- HC-SR04 マウント (中央完全開放・外周固定モデル) ---
$fn = 60;

// 単位変換と基本寸法
inch = 25.4;
pcb_w = 1.77 * inch; 
pcb_h = 0.78 * inch;
sensor_r = 16.5 / 2;
sensor_dist = 26.0;

// ネジ穴ピッチ (実測に合わせて調整)
hole_pitch_w = 40.5; 
hole_pitch_h = 15.5; 

// マウント設定
thick = 3.0;
base_len = 25.0;
lift_z = 10.0;
pcb_screw_r = 1.2;

union() {
    // 1. メイン構造 (外周のみで支える)
    difference() {
        // パネル全体
        translate([-pcb_w/2 - 2, 0, 0])
            cube([pcb_w + 4, thick, pcb_h + lift_z + 2]);
        
        // センサーの筒用穴
        translate([-sensor_dist/2, -1, pcb_h/2 + lift_z])
            rotate([-90, 0, 0]) cylinder(h = thick + 2, r = sensor_r);
        translate([sensor_dist/2, -1, pcb_h/2 + lift_z])
            rotate([-90, 0, 0]) cylinder(h = thick + 2, r = sensor_r);
        
        // ★中央を完全にくり抜く (トランスデューサーの内側も削る)
        // slit_widthを大きくして、筒の内側の肉を排除
        slit_width = 22.0; 
        translate([-slit_width/2, -1, lift_z - 1])
            cube([slit_width, thick + 2, pcb_h + 15]); 
            
        // 基板固定用の4箇所のネジ穴
        for(x = [-hole_pitch_w/2, hole_pitch_w/2]) {
            for(z = [lift_z + (pcb_h - hole_pitch_h)/2, lift_z + (pcb_h + hole_pitch_h)/2]) {
                translate([x, -1, z])
                    rotate([-90, 0, 0]) cylinder(h = thick + 2, r = pcb_screw_r);
            }
        }
    }

    // 2. ベースプレート
    difference() {
        translate([-pcb_w/2 - 2, -base_len + thick, 0])
            cube([pcb_w + 4, base_len, thick]);
        
        // ベース固定用 M3ネジ穴 (左右に配置)
        translate([-(pcb_w/2 - 5), -base_len/2 + thick, -1]) cylinder(h=thick+2, r=1.7);
        translate([(pcb_w/2 - 5), -base_len/2 + thick, -1]) cylinder(h=thick+2, r=1.7);
    }
}