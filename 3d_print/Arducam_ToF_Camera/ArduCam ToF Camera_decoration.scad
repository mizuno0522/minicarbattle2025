// --- 設定パラメータ (本体と完全に同期) ---
target_height = 100;    // センサー中心までの高さ
board_size = 38;        // 基板外寸
mount_hole_dist = 30.5; // カメラネジ穴間隔
hole_dia = 3.4;         // M3ネジ用

plate_w = 50;           // 化粧板の幅
plate_h = 50;           // 化粧板の高さ
plate_thickness = 2.0;  // 板厚

$fn = 60;

// 本体の支柱の天面（一番上）の高さ = 119mm
post_top_z = target_height + (board_size / 2); 

// 化粧板の上端を支柱の天面に合わせるための配置
// 中心位置を調整： 天面から板の高さの半分(25mm)下がった位置に配置
translate([0, 0, post_top_z - (plate_h / 2)])
    difference() {
        // 1. メインの板 (50x50mm)
        // 原点中心で作成
        cube([plate_w, plate_thickness, plate_h], center = true);

        // 2. 4つのネジ穴
        // 穴の高さは絶対座標で target_height を中心にする必要がある
        // 板の中心からの相対距離 = (絶対高さ) - (板の中心の絶対高さ)
        plate_center_z = post_top_z - (plate_h / 2);
        relative_z_offset = target_height - plate_center_z;

        for(x = [-mount_hole_dist/2, mount_hole_dist/2]) {
            for(z_rel = [-mount_hole_dist/2, mount_hole_dist/2]) {
                // Z軸はセンサー中心(target_height)からの相対位置で配置
                translate([x, -plate_thickness, relative_z_offset + z_rel]) 
                    rotate([-90, 0, 0])
                        cylinder(d = hole_dia, h = plate_thickness * 2);
            }
        }
    }