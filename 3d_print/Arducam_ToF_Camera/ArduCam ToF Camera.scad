// --- 設定パラメータ (単位: mm) ---
target_height = 100;    // センサー中心までの高さ
board_size = 38;        // 基板外寸
mount_hole_dist = 30.5; // カメラネジ穴間隔
hole_dia = 3.4;         // M3ネジ用
base_hole_dia = 5.5;    // M5ネジ用 (台座固定)
thickness = 6;          // 板の厚み
post_width = 50;        // 支柱の幅
base_d = 50;            // 台座の奥行
brace_size = 60;        // 補強リブの高さ

$fn = 60;

// 1. 台座 (左右2箇所の固定穴)
difference() {
    cube([post_width, base_d, thickness]);
    // 左の穴
    translate([10, base_d/2, -1]) cylinder(d=base_hole_dia, h=thickness+2);
    // 右の穴
    translate([post_width-10, base_d/2, -1]) cylinder(d=base_hole_dia, h=thickness+2);
}

// 2. 支柱 兼 取付板 (前面フラット・中央くり抜き)
difference() {
    // 垂直な板
    cube([post_width, thickness, target_height + (board_size/2)]);
    
    // 中央の大きな穴 (レンズ・コネクタ・配線用)
    translate([post_width/2, thickness/2, target_height])
        cube([board_size-8, thickness+2, board_size-8], center=true);
        
    // カメラ固定用の4つのネジ穴 (貫通)
    translate([post_width/2, thickness/2, target_height]) {
        for(x = [-mount_hole_dist/2, mount_hole_dist/2]) {
            for(z = [-mount_hole_dist/2, mount_hole_dist/2]) {
                translate([x, 0, z]) rotate([90, 0, 0]) 
                    cylinder(d=hole_dia, h=thickness+4, center=true);
            }
        }
    }
}

// 3. 背面トラス補強 (三角リブ)
// 構文エラーを避けるため、シンプルな形状で作成
translate([0, thickness, 0])
    linear_extrude(height = post_width)
        rotate([0, -90, 0])
            polygon(points=[[0,0], [brace_size,0], [0,brace_size-10]]);