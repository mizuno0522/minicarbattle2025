// --- 化粧板 設定パラメータ (単位: mm) ---
plate_size = 50;        // 化粧板の縦横幅
plate_thickness = 1.5;  // 板厚
mount_hole_dist = 30.5; // カメラネジ穴間隔（本体と共通）
hole_dia = 3.4;         // M3ネジ用穴径

$fn = 60;

// 化粧板の生成
difference() {
    // 1. メインの板
    cube([plate_size, plate_size, plate_thickness], center = true);

    // 2. カメラ固定用の4つのネジ穴
    // 本体側の座標系と合わせるため、中心から配置
    for(x = [-mount_hole_dist/2, mount_hole_dist/2]) {
        for(y = [-mount_hole_dist/2, mount_hole_dist/2]) {
            translate([x, y, -plate_thickness]) 
                cylinder(d = hole_dia, h = plate_thickness * 2);
        }
    }
    
    // 3. 中央の配線逃げ穴（必要に応じて有効化してください）
    // 基板背面のコネクタや配線を裏に逃がす必要がある場合は、以下の行のコメントを外してください
    // cube([25, 25, plate_thickness + 2], center = true);
}