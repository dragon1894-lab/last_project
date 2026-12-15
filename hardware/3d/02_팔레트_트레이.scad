// 팔레트 트레이: 처음 AA 건전지 10개를 − 극이 위로 오게 세워 두는 판 (디팔레타이징 대상)
// 단위 mm
$fn = 64;

cols      = 5;
rows      = 2;
pitch     = 22;    // 칸 간격 (집게가 옆 건전지에 걸리지 않게 넉넉히)
hole_d    = 15.5;  // AA 14.5 + 여유 1
hole_dep  = 12;    // 꽂히는 깊이
base_t    = 3;     // 바닥 두께
margin    = 6;     // 가장자리 여백

w = (cols - 1) * pitch + hole_d + 2 * margin;
d = (rows - 1) * pitch + hole_d + 2 * margin;
h = base_t + hole_dep;

difference() {
    cube([w, d, h]);
    for (c = [0 : cols - 1], r = [0 : rows - 1]) {
        x = margin + hole_d / 2 + c * pitch;
        y = margin + hole_d / 2 + r * pitch;
        translate([x, y, base_t]) cylinder(d = hole_d, h = hole_dep + 1);
        translate([x, y, h - 1.5]) cylinder(d1 = hole_d, d2 = hole_d + 3, h = 1.51);
    }
    // 칸 번호 홈 (1~10, 앞줄부터)
    for (c = [0 : cols - 1], r = [0 : rows - 1])
        translate([margin + hole_d / 2 + c * pitch - 3, r == 0 ? 1 : d - 4, h - 0.6])
            linear_extrude(0.61) text(str(r * cols + c + 1), size = 3);
}
