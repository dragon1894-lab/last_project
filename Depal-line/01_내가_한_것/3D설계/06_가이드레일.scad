// 가이드 레일: 퍽이 벨트 위를 한 줄로 지나가게 잡아 주고, 측정 위치에 스프링 접점을 다는 자리
// 컨베이어 프레임 구멍 간격, 레일 길이, 스프링 접점 위치를 실측하고 바꾸세요.
// 단위 mm
$fn = 48;

rail_len        = 160;     // 레일 길이
rail_h     = 20;      // 벨트 위로 올라오는 높이
rail_t     = 3;
tab_h      = 12;      // 프레임에 다는 아래쪽 판
slot_len   = 8;       // M4 볼트 긴 구멍 (위치 조정용)
slot_d     = 4.4;
mount_x    = [20, 80, 140];   // 프레임 볼트 위치

spring_x   = 80;      // 전압 측정 위치 (레일 시작점 기준)
spring_w   = 12.5;    // 스프링 판 자리 폭
spring_h   = 14.5;
spring_dep = 0.8;
spring_z   = 6.5;     // 스프링 판 아래쪽 높이 (퍽 옆면 접점판 높이와 맞춤)
flare      = 10;      // 양 끝 벌어짐 (퍽 진입 유도)

module slot(x) {
    hull() for (dx = [-slot_len / 2, slot_len / 2])
        translate([x + dx, -0.1, -tab_h / 2]) rotate([-90, 0, 0]) cylinder(d = slot_d, h = rail_t + 0.2);
}

difference() {
    union() {
        translate([0, 0, 0]) cube([rail_len, rail_t, rail_h]);
        translate([0, 0, -tab_h]) cube([rail_len, rail_t, tab_h]);
        for (e = [0, 1]) translate([e == 0 ? 0 : rail_len, 0, 0]) rotate([0, 0, e == 0 ? 25 : -25])
            translate([e == 0 ? -flare : 0, 0, 0]) cube([flare, rail_t, rail_h]);
    }
    for (x = mount_x) slot(x);
    translate([spring_x - spring_w / 2, -0.01, spring_z]) cube([spring_w, spring_dep, spring_h]);   // 스프링 판 자리 (퍽 쪽 면)
    for (dz = [3, spring_h - 3]) translate([spring_x, -0.1, spring_z + dz]) rotate([-90, 0, 0]) cylinder(d = 2.2, h = rail_t + 0.2);   // 판 고정·전선 구멍
}
