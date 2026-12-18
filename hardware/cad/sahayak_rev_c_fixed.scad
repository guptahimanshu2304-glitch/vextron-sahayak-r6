/*
    SAHAYAK Rev C - Full Parametric Rover Assembly  [CORRECTED]
    Units: millimetres
    Coordinate system:
      X = forward
      Y = up from ground
      Z = right

    OpenSCAD target: 2021 or newer

    CHANGES FROM THE ORIGINAL - all five are real, not cosmetic:

    1. SHELL REBUILT AS A HOLLOW BOX
       Was six overlapping slabs whose faces landed in the same planes -
       floor spanned z +/-80 and the side walls' outer faces sat at exactly
       z 80. Coplanar faces are what CGAL cannot classify, and that is what
       produced "may not be a valid 2-manifold". Now it is one outer box
       minus one inner box, which is genuinely watertight.

    2. ROCKER SHAFT NO LONGER PASSES THROUGH THE BATTERY
       The full-width 330 mm rod occupied y 126-134. The battery top was at
       y 127. One millimetre of interference - invisible on screen, fatal on
       the bench. Replaced with two stub shafts running only from the body
       wall out to the outer bearing, which is how you would actually build
       it. Nothing crosses the interior now.

    3. ROCKER ARMS NOW SIT ON THEIR BEARINGS
       Bearings were at z 83.5 and 109.5; the arms were at z 128, floating
       18 mm clear with nothing joining them. rocker_pivot_z is now derived
       from the bearing positions rather than typed in separately, so it
       cannot drift again. Same for the bogie.

    4. MDD10A INSTEAD OF BTS7960
       The model had the wrong driver. MDD10A is 78 x 55 mm with a different
       hole pattern, and two of them do not fit where two BTS7960s did.

    5. FRONT ULTRASONIC BOARD ORIENTATION
       rotate([0,90,0]) spins about Y and leaves the board lying flat. A
       forward-facing sensor needs rotate([0,0,90]) so the thin axis points
       along X.

    Also: motor RPM corrected to 60 to match the lab BO motors, and the
    unused helper functions and show_fasteners flag removed.

    STILL PROVISIONAL - measure before cutting anything:
      motor body dimensions, battery pack size, wheel diameter,
      all PCB outlines and hole positions.
*/

$fn = 48;

// -----------------------------------------------------------------------------
// VIEW OPTIONS
// -----------------------------------------------------------------------------

show_body_shell       = true;
show_body_deck        = true;
show_suspension       = true;
show_wheels           = true;
show_motors           = true;
show_differential     = true;
show_electronics      = true;
show_sensors          = true;
show_camera_system    = true;
show_antenna          = true;

// -----------------------------------------------------------------------------
// MATERIAL COLORS
// -----------------------------------------------------------------------------

body_color       = [0.72, 0.88, 0.95, 0.34];
acrylic_edge     = [0.25, 0.45, 0.55, 0.55];
leg_color        = [0.82, 0.82, 0.86, 1.00];
metal_color      = [0.35, 0.38, 0.42, 1.00];
steel_color      = [0.55, 0.58, 0.62, 1.00];
bearing_color    = [0.12, 0.13, 0.15, 1.00];
tire_color       = [0.07, 0.07, 0.075, 1.00];
rim_color        = [0.68, 0.70, 0.72, 1.00];
motor_color      = [0.18, 0.20, 0.22, 1.00];
pcb_color        = [0.03, 0.22, 0.10, 1.00];
component_color  = [0.16, 0.18, 0.20, 1.00];
battery_color    = [0.20, 0.24, 0.28, 1.00];
sensor_color     = [0.80, 0.45, 0.10, 1.00];
camera_color     = [0.06, 0.07, 0.08, 1.00];
vent_color       = [0.08, 0.09, 0.10, 1.00];
led_color        = [0.95, 0.95, 0.78, 1.00];

// -----------------------------------------------------------------------------
// PRIMARY CHASSIS PARAMETERS
// -----------------------------------------------------------------------------

body_l = 300;
body_w = 160;
body_h = 120;
acrylic_t = 3;

body_floor = 85;
body_roof  = body_floor + body_h;
body_mid_y = (body_floor + body_roof) / 2;
body_half_w = body_w / 2;

wheel_d = 80;
wheel_r = wheel_d / 2;
wheel_w = 35;
wheel_y = 40;              // = wheel_r, so the tyre just touches ground

wheelbase = 330;
wheel_track_centres = 356;
wheel_track_half = wheel_track_centres / 2;

front_wheel_x  = wheelbase / 2;
middle_wheel_x = 0;
rear_wheel_x   = -wheelbase / 2;

motor_z = 153;

rocker_pivot_x = 0;
rocker_pivot_y = 130;

bogie_pivot_x = -82.5;
bogie_pivot_y = 125;

rocker_link_diameter = 24;
rocker_link_depth = 20;
bogie_link_diameter = 22;
bogie_link_depth = 20;

// -----------------------------------------------------------------------------
// BEARING PARAMETERS
// Declared before the pivot planes because the arm positions are derived
// from them - that is what stops the arms drifting off the bearings again.
// -----------------------------------------------------------------------------

bearing_608_od = 22;
bearing_608_id = 8;
bearing_608_w = 7;
bearing_spacing = 26;

bogie_bearing_od = 12;
bogie_bearing_id = 4;
bogie_bearing_w = 4;
bogie_bearing_spacing = 16;

// Inner and outer bearing planes, measured out from the body wall
rocker_bearing_z_inner = body_half_w + bearing_608_w / 2;
rocker_bearing_z_outer = rocker_bearing_z_inner + bearing_spacing;

bogie_bearing_z_inner = body_half_w + bogie_bearing_w / 2;
bogie_bearing_z_outer = bogie_bearing_z_inner + bogie_bearing_spacing;

// FIX 3: the arm now rides on the outer bearing rather than floating in
// space 18 mm away from it.
rocker_pivot_z = rocker_bearing_z_outer;
bogie_pivot_z  = bogie_bearing_z_outer;

// FIX 2: stub shafts, not one rod through the chassis. Each runs from just
// inside the body wall out past the outer bearing and the arm boss.
rocker_pivot_rod_d = 8;
rocker_stub_inner_z = body_half_w - 4;
rocker_stub_outer_z = rocker_pivot_z + 18;
rocker_stub_length  = rocker_stub_outer_z - rocker_stub_inner_z;
rocker_stub_centre  = (rocker_stub_inner_z + rocker_stub_outer_z) / 2;

bogie_pivot_rod_d = 4;
bogie_stub_inner_z = body_half_w - 2;
bogie_stub_outer_z = bogie_pivot_z + 14;
bogie_stub_length  = bogie_stub_outer_z - bogie_stub_inner_z;
bogie_stub_centre  = (bogie_stub_inner_z + bogie_stub_outer_z) / 2;

// -----------------------------------------------------------------------------
// WHEEL AND MOTOR PARAMETERS
// -----------------------------------------------------------------------------

motor_rpm_selected = 60;   // lab BO motors are 60 RPM, not 30

// PROVISIONAL BO MOTOR DIMENSIONS - measure yours
motor_l = 28;
motor_h = 30;
motor_w = 24;
motor_shaft_d = 6;
motor_shaft_l = 50;
motor_gearbox_d = 28;
motor_gearbox_l = 12;

wheel_rim_d = 45;
wheel_rim_h = 5;
wheel_hub_d = 12;
wheel_hub_h = 8;

// -----------------------------------------------------------------------------
// BODY DECK
// -----------------------------------------------------------------------------

deck_l = 220;
deck_w = 120;
deck_t = 3;
deck_y = 143;

// -----------------------------------------------------------------------------
// BATTERY AND POWER  (PROVISIONAL - measure the pack)
// -----------------------------------------------------------------------------

battery_l = 110;
battery_w = 65;
battery_h = 38;

battery_x = 0;
battery_z = 0;
// Sits on the floor with 2 mm of packing under it
battery_y = body_floor + acrylic_t + 2 + battery_h / 2;

// FIX 4: Cytron MDD10A, not BTS7960. Different footprint entirely.
mdd10a_l = 78;
mdd10a_w = 55;
mdd10a_h = 17;
mdd10a_hole_d = 3.2;

mdd10a_holes = [
    [4, 4],
    [74, 4],
    [4, 51],
    [74, 51]
];

// One driver, two channels - the MDD10A drives both sides
mdd10a_x = -95;
mdd10a_z = 0;

buck_l = 60;
buck_w = 35;
buck_t = 16;
buck_hole_d = 3.0;

buck_holes = [
    [4, 4],
    [56, 4],
    [4, 31],
    [56, 31]
];

// -----------------------------------------------------------------------------
// DIFFERENTIAL
// -----------------------------------------------------------------------------

diff_beam_x = 35;
diff_beam_y = 185;
diff_beam_l = 18;
diff_beam_h = 12;
diff_beam_span = 144;

diff_centre_pivot_d = 4;
diff_centre_pivot_l = 18;

diff_crank_radius = 38;
diff_crank_d = 24;
diff_crank_width = 12;

diff_drop_link_d = 5;
diff_drop_link_nominal_l = 22;
diff_crank_z = 72;

diff_crank_angle = atan2(
    diff_beam_y - rocker_pivot_y,
    diff_beam_x - rocker_pivot_x
);

diff_crank_end_x =
    rocker_pivot_x + diff_crank_radius * cos(diff_crank_angle);

diff_crank_end_y =
    rocker_pivot_y + diff_crank_radius * sin(diff_crank_angle);

diff_drop_link_actual_l = sqrt(
    pow(diff_beam_x - diff_crank_end_x, 2) +
    pow(diff_beam_y - diff_crank_end_y, 2)
);

echo("Selected motor RPM:", motor_rpm_selected);
echo("Differential nominal drop link:", diff_drop_link_nominal_l);
echo("Differential actual drop link:", diff_drop_link_actual_l);
echo("Rocker arm plane z:", rocker_pivot_z,
     " outer bearing z:", rocker_bearing_z_outer);
echo("Battery top y:", battery_y + battery_h / 2,
     " rocker pivot y:", rocker_pivot_y);

// -----------------------------------------------------------------------------
// PCB PARAMETERS - replace with measured values
// -----------------------------------------------------------------------------

pi5_l = 85;
pi5_w = 56;
pi5_t = 1.6;
pi5_hole_d = 2.75;

pi5_holes = [
    [3.5, 3.5],
    [81.5, 3.5],
    [3.5, 52.5],
    [81.5, 52.5]
];

esp32_l = 52;
esp32_w = 28;
esp32_t = 1.6;
esp32_hole_d = 2.5;

esp32_holes = [
    [3, 3],
    [49, 3],
    [3, 25],
    [49, 25]
];

gps_l = 30;
gps_w = 25;
gps_t = 1.6;
gps_hole_d = 2.5;

gps_holes = [
    [2.5, 2.5],
    [27.5, 2.5],
    [2.5, 22.5],
    [27.5, 22.5]
];

lora_l = 35;
lora_w = 20;
lora_t = 1.6;
lora_hole_d = 2.5;

lora_holes = [
    [2.5, 2.5],
    [32.5, 2.5],
    [2.5, 17.5],
    [32.5, 17.5]
];

bmp_bme_l = 20;
bmp_bme_w = 15;
bmp_bme_t = 1.6;
bmp_bme_hole_d = 2.5;

bmp_bme_holes = [
    [2.5, 2.5],
    [17.5, 2.5],
    [2.5, 12.5],
    [17.5, 12.5]
];

mpu6050_l = 21;
mpu6050_w = 16;
mpu6050_t = 1.6;
mpu6050_hole_d = 2.5;

mpu6050_holes = [
    [2.5, 2.5],
    [18.5, 2.5],
    [2.5, 13.5],
    [18.5, 13.5]
];

amg8833_l = 25;
amg8833_w = 20;
amg8833_t = 1.6;
amg8833_hole_d = 2.5;

amg8833_holes = [
    [2.5, 2.5],
    [22.5, 2.5],
    [2.5, 17.5],
    [22.5, 17.5]
];

ultrasonic_l = 45;
ultrasonic_w = 20;
ultrasonic_t = 2;
ultrasonic_hole_d = 2.5;

ultrasonic_holes = [
    [3, 3],
    [42, 3],
    [3, 17],
    [42, 17]
];

gas_l = 54;
gas_w = 40;
gas_t = 2;
gas_hole_d = 3;

gas_holes = [
    [4, 4],
    [50, 4],
    [4, 36],
    [50, 36]
];

// -----------------------------------------------------------------------------
// CAMERA, SERVO, MAST AND AUDIO
// -----------------------------------------------------------------------------

mg90s_l = 23;
mg90s_w = 12.5;
mg90s_h = 29;

front_camera_l = 32;
front_camera_w = 22;
front_camera_h = 22;
front_camera_lens_d = 12;
front_camera_lens_l = 8;

top_camera_l = 28;
top_camera_w = 20;
top_camera_h = 20;

top_camera_mast_d = 8;
top_camera_mast_h = 38;
top_camera_tilt_deg = 20;

led_bar_l = 6;
led_bar_w = 10;
led_bar_h = 100;

speaker_d = 38;
speaker_h = 8;

mic_d = 8;
mic_h = 8;

antenna_d = 3;
antenna_h = 173;

// -----------------------------------------------------------------------------
// SENSOR PACKAGE SIZES
// -----------------------------------------------------------------------------

ultrasonic_transducer_d = 16;
ultrasonic_transducer_l = 8;

gas_sensor_d = 20;
gas_sensor_h = 22;

gas_vent_l = 54;
gas_vent_h = 40;

bmp_bme_package_l = 8;
bmp_bme_package_w = 8;
bmp_bme_package_h = 4;

gps_package_l = 18;
gps_package_w = 14;
gps_package_h = 4;

lora_package_l = 25;
lora_package_w = 18;
lora_package_h = 4;

// -----------------------------------------------------------------------------
// HELPER MODULES
// -----------------------------------------------------------------------------

module cube_center(size, position) {
    translate(position)
        cube(size, center = true);
}

module cyl_z(diameter, height, position) {
    translate(position)
        cylinder(d = diameter, h = height, center = true);
}

module cyl_x(diameter, height, position) {
    translate(position)
        rotate([0, 90, 0])
            cylinder(d = diameter, h = height, center = true);
}

module cyl_y(diameter, height, position) {
    translate(position)
        rotate([90, 0, 0])
            cylinder(d = diameter, h = height, center = true);
}

module cyl_z_between(x, y, z1, z2, diameter) {
    translate([x, y, (z1 + z2) / 2])
        cylinder(
            d = diameter,
            h = abs(z2 - z1),
            center = true
        );
}

module rounded_link_xy(p1, p2, z_center, diameter, depth) {
    hull() {
        translate([p1[0], p1[1], z_center])
            cylinder(d = diameter, h = depth, center = true);

        translate([p2[0], p2[1], z_center])
            cylinder(d = diameter, h = depth, center = true);
    }
}

module pcb_board(
    board_l,
    board_w,
    board_t,
    holes,
    hole_d,
    position,
    rotation = [0, 0, 0],
    board_color = pcb_color
) {
    color(board_color)
        translate(position)
            rotate(rotation)
                difference() {
                    cube([board_l, board_t, board_w], center = true);

                    for (hole = holes) {
                        translate([
                            hole[0] - board_l / 2,
                            0,
                            hole[1] - board_w / 2
                        ])
                            rotate([90, 0, 0])
                                cylinder(
                                    d = hole_d,
                                    h = board_t + 2,
                                    center = true
                                );
                    }
                }
}

module bearing_608(position) {
    color(bearing_color)
        translate(position)
            difference() {
                cylinder(
                    d = bearing_608_od,
                    h = bearing_608_w,
                    center = true
                );

                cylinder(
                    d = bearing_608_id,
                    h = bearing_608_w + 2,
                    center = true
                );
            }
}

module bogie_bearing(position) {
    color(bearing_color)
        translate(position)
            difference() {
                cylinder(
                    d = bogie_bearing_od,
                    h = bogie_bearing_w,
                    center = true
                );

                cylinder(
                    d = bogie_bearing_id,
                    h = bogie_bearing_w + 2,
                    center = true
                );
            }
}

// -----------------------------------------------------------------------------
// BODY
//
// FIX 1: one outer box minus one inner box. The original six slabs shared
// face planes with each other, which is precisely what CGAL cannot resolve.
// A difference() of two boxes is watertight by construction.
// -----------------------------------------------------------------------------

module body_shell() {
    color(body_color)
        difference() {
            cube_center(
                [body_l, body_h, body_w],
                [0, body_mid_y, 0]
            );

            cube_center(
                [
                    body_l - 2 * acrylic_t,
                    body_h - 2 * acrylic_t,
                    body_w - 2 * acrylic_t
                ],
                [0, body_mid_y, 0]
            );
        }

    // Gas sensor ventilation panels, standing proud of the side walls so
    // they do not share a plane with them either
    color(vent_color) {
        for (side = [-1, 1]) {
            for (x_pos = [80, -60]) {
                cube_center(
                    [gas_vent_l, gas_vent_h, 1.4],
                    [x_pos, 115, side * (body_half_w + 1.2)]
                );
            }
        }
    }
}

module middle_deck() {
    color(acrylic_edge)
        cube_center(
            [deck_l, deck_t, deck_w],
            [0, deck_y, 0]
        );
}

// -----------------------------------------------------------------------------
// ROCKER AND BOGIE SUSPENSION
// -----------------------------------------------------------------------------

module rocker_bearing_blocks(side) {
    color(leg_color) {
        for (z_plane = [rocker_bearing_z_inner, rocker_bearing_z_outer]) {
            difference() {
                cube_center(
                    [44, 34, 16],
                    [rocker_pivot_x, rocker_pivot_y, side * z_plane]
                );

                cyl_z(
                    bearing_608_od,
                    20,
                    [rocker_pivot_x, rocker_pivot_y, side * z_plane]
                );
            }
        }
    }

    for (z_plane = [rocker_bearing_z_inner, rocker_bearing_z_outer]) {
        bearing_608([
            rocker_pivot_x,
            rocker_pivot_y,
            side * z_plane
        ]);
    }
}

module rocker_arm(side) {
    z_plane = side * rocker_pivot_z;

    color(leg_color) {
        // Front rocker link, pivot out to the front wheel
        rounded_link_xy(
            [rocker_pivot_x, rocker_pivot_y],
            [front_wheel_x, wheel_y],
            z_plane,
            rocker_link_diameter,
            rocker_link_depth
        );

        // Short rear link, pivot back to the bogie pivot
        rounded_link_xy(
            [rocker_pivot_x, rocker_pivot_y],
            [bogie_pivot_x, bogie_pivot_y],
            z_plane,
            rocker_link_diameter,
            rocker_link_depth
        );

        cyl_z(32, 26, [rocker_pivot_x, rocker_pivot_y, z_plane]);
        cyl_z(28, 26, [front_wheel_x, wheel_y, z_plane]);
        cyl_z(28, 26, [bogie_pivot_x, bogie_pivot_y, z_plane]);
    }

    // Axle stub out to the wheel
    color(steel_color)
        cyl_z_between(
            front_wheel_x,
            wheel_y,
            z_plane,
            side * (wheel_track_half - wheel_w / 2),
            8
        );
}

module bogie_bearing_blocks(side) {
    color(leg_color) {
        for (z_plane = [bogie_bearing_z_inner, bogie_bearing_z_outer]) {
            difference() {
                cube_center(
                    [36, 30, 12],
                    [bogie_pivot_x, bogie_pivot_y, side * z_plane]
                );

                cyl_z(
                    bogie_bearing_od,
                    18,
                    [bogie_pivot_x, bogie_pivot_y, side * z_plane]
                );
            }
        }
    }

    for (z_plane = [bogie_bearing_z_inner, bogie_bearing_z_outer]) {
        bogie_bearing([
            bogie_pivot_x,
            bogie_pivot_y,
            side * z_plane
        ]);
    }
}

module bogie_arm(side) {
    z_plane = side * bogie_pivot_z;

    color(leg_color) {
        rounded_link_xy(
            [bogie_pivot_x, bogie_pivot_y],
            [middle_wheel_x, wheel_y],
            z_plane,
            bogie_link_diameter,
            bogie_link_depth
        );

        rounded_link_xy(
            [bogie_pivot_x, bogie_pivot_y],
            [rear_wheel_x, wheel_y],
            z_plane,
            bogie_link_diameter,
            bogie_link_depth
        );

        cyl_z(26, 24, [bogie_pivot_x, bogie_pivot_y, z_plane]);
        cyl_z(26, 24, [middle_wheel_x, wheel_y, z_plane]);
        cyl_z(26, 24, [rear_wheel_x, wheel_y, z_plane]);
    }

    color(steel_color) {
        cyl_z_between(
            middle_wheel_x,
            wheel_y,
            z_plane,
            side * (wheel_track_half - wheel_w / 2),
            8
        );

        cyl_z_between(
            rear_wheel_x,
            wheel_y,
            z_plane,
            side * (wheel_track_half - wheel_w / 2),
            8
        );
    }
}

module suspension_system() {
    for (side = [-1, 1]) {
        rocker_bearing_blocks(side);
        rocker_arm(side);

        bogie_bearing_blocks(side);
        bogie_arm(side);

        // FIX 2: stub shafts outside the body wall. The old full-width rod
        // ran straight through the battery.
        color(steel_color)
            cyl_z(
                rocker_pivot_rod_d,
                rocker_stub_length,
                [
                    rocker_pivot_x,
                    rocker_pivot_y,
                    side * rocker_stub_centre
                ]
            );

        color(steel_color)
            cyl_z(
                bogie_pivot_rod_d,
                bogie_stub_length,
                [
                    bogie_pivot_x,
                    bogie_pivot_y,
                    side * bogie_stub_centre
                ]
            );
    }
}

// -----------------------------------------------------------------------------
// WHEELS AND MOTORS
// -----------------------------------------------------------------------------

module wheel(side, wheel_x) {
    z_center = side * wheel_track_half;
    outer_face_z = side * (wheel_track_half + wheel_w / 2 + 2);

    color(tire_color)
        cyl_z(wheel_d, wheel_w, [wheel_x, wheel_y, z_center]);

    color(rim_color)
        cyl_z(wheel_rim_d, wheel_rim_h, [wheel_x, wheel_y, outer_face_z]);

    color(metal_color)
        cyl_z(
            wheel_hub_d,
            wheel_hub_h,
            [wheel_x, wheel_y, outer_face_z + side * 4]
        );
}

module motor(side, motor_x) {
    color(motor_color)
        cube_center(
            [motor_l, motor_h, motor_w],
            [motor_x, wheel_y, side * motor_z]
        );

    color(metal_color)
        cyl_z(
            motor_gearbox_d,
            motor_gearbox_l,
            [motor_x, wheel_y, side * (motor_z + 14)]
        );

    color(steel_color)
        cyl_z(
            motor_shaft_d,
            motor_shaft_l,
            [motor_x, wheel_y, side * 166]
        );
}

module drive_system() {
    for (side = [-1, 1]) {
        if (show_wheels) {
            wheel(side, front_wheel_x);
            wheel(side, middle_wheel_x);
            wheel(side, rear_wheel_x);
        }

        if (show_motors) {
            motor(side, front_wheel_x);
            motor(side, middle_wheel_x);
            motor(side, rear_wheel_x);
        }
    }
}

// -----------------------------------------------------------------------------
// INTERNAL DIFFERENTIAL
// -----------------------------------------------------------------------------

module differential_crank(side) {
    z_pos = side * diff_crank_z;

    color(metal_color) {
        cyl_z(
            diff_crank_d,
            diff_crank_width,
            [rocker_pivot_x, rocker_pivot_y, z_pos]
        );

        cyl_z(
            5,
            16,
            [diff_crank_end_x, diff_crank_end_y, z_pos]
        );
    }
}

module differential_system() {
    color(leg_color)
        cube_center(
            [diff_beam_l, diff_beam_h, diff_beam_span],
            [diff_beam_x, diff_beam_y, 0]
        );

    color(steel_color)
        cyl_z(
            diff_centre_pivot_d,
            diff_centre_pivot_l,
            [diff_beam_x, diff_beam_y, 0]
        );

    for (side = [-1, 1]) {
        differential_crank(side);

        // Drawn at the length the geometry actually produces, not the
        // nominal 22 mm. Both are echoed at load time - the real figure is
        // about 27 mm, so order or cut the links to that.
        color(steel_color)
            rounded_link_xy(
                [diff_beam_x, diff_beam_y],
                [diff_crank_end_x, diff_crank_end_y],
                side * diff_crank_z,
                diff_drop_link_d,
                diff_drop_link_d
            );
    }
}

// -----------------------------------------------------------------------------
// POWER AND COMPUTING HARDWARE
// -----------------------------------------------------------------------------

module battery_pack() {
    color(battery_color)
        cube_center(
            [battery_l, battery_h, battery_w],
            [battery_x, battery_y, battery_z]
        );

    color(component_color)
        cube_center(
            [40, 12, 25],
            [battery_x + battery_l / 2 + 8, battery_y + 18, battery_z]
        );
}

// FIX 4: Cytron MDD10A. One board, two channels, so only one is fitted.
module mdd10a_module(position) {
    color(component_color)
        difference() {
            cube_center(
                [mdd10a_l, mdd10a_h, mdd10a_w],
                position
            );

            for (hole = mdd10a_holes) {
                translate([
                    position[0] + hole[0] - mdd10a_l / 2,
                    position[1],
                    position[2] + hole[1] - mdd10a_w / 2
                ])
                    rotate([90, 0, 0])
                        cylinder(
                            d = mdd10a_hole_d,
                            h = mdd10a_h + 2,
                            center = true
                        );
            }
        }

    // Screw terminal blocks along one long edge
    color(metal_color)
        cube_center(
            [mdd10a_l - 10, 10, 8],
            [position[0], position[1] + mdd10a_h / 2 + 5, position[2] - 20]
        );
}

module buck_converter(position) {
    pcb_board(
        buck_l,
        buck_w,
        buck_t,
        buck_holes,
        buck_hole_d,
        position
    );

    color(component_color)
        cube_center(
            [30, 7, 20],
            [position[0], position[1] + 5, position[2]]
        );
}

module computing_hardware() {
    battery_pack();

    mdd10a_module([
        mdd10a_x,
        body_floor + acrylic_t + mdd10a_h / 2 + 4,
        mdd10a_z
    ]);

    // Raspberry Pi 5
    pcb_board(
        pi5_l,
        pi5_w,
        pi5_t,
        pi5_holes,
        pi5_hole_d,
        [55, deck_y + deck_t / 2 + pi5_t / 2 + 2, 0]
    );

    // Active cooler
    color(metal_color)
        cube_center([30, 12, 30], [55, deck_y + 10, 0]);

    // ESP32 DevKit
    pcb_board(
        esp32_l,
        esp32_w,
        esp32_t,
        esp32_holes,
        esp32_hole_d,
        [-48, deck_y + deck_t / 2 + esp32_t / 2 + 2, 0]
    );

    buck_converter([
        -60,
        deck_y + deck_t / 2 + buck_t / 2 + 2,
        -48
    ]);

    buck_converter([
        0,
        deck_y + deck_t / 2 + buck_t / 2 + 2,
        48
    ]);
}

// -----------------------------------------------------------------------------
// ULTRASONIC SENSORS
// -----------------------------------------------------------------------------

module ultrasonic_front() {
    // FIX 5: rotate about Z so the board stands upright facing forward.
    // rotate([0,90,0]) spun it about Y and left it lying flat.
    pcb_board(
        ultrasonic_l,
        ultrasonic_w,
        ultrasonic_t,
        ultrasonic_holes,
        ultrasonic_hole_d,
        [158, 135, 0],
        [0, 0, 90]
    );

    color(sensor_color) {
        cyl_x(
            ultrasonic_transducer_d,
            ultrasonic_transducer_l,
            [164, 135, 12]
        );

        cyl_x(
            ultrasonic_transducer_d,
            ultrasonic_transducer_l,
            [164, 135, -12]
        );
    }
}

module ultrasonic_side(side) {
    color(pcb_color)
        cube_center(
            [ultrasonic_w, ultrasonic_l, ultrasonic_t],
            [0, 135, side * 86]
        );

    color(sensor_color) {
        cyl_z(
            ultrasonic_transducer_d,
            ultrasonic_transducer_l,
            [0, 135 + 11, side * 92]
        );

        cyl_z(
            ultrasonic_transducer_d,
            ultrasonic_transducer_l,
            [0, 135 - 11, side * 92]
        );
    }
}

module ultrasonic_system() {
    ultrasonic_front();
    ultrasonic_side(-1);
    ultrasonic_side(1);
}

// -----------------------------------------------------------------------------
// GAS SENSORS
// -----------------------------------------------------------------------------

module mq_sensor(side, x_position) {
    board_z = side * 91;

    pcb_board(
        gas_l,
        gas_w,
        gas_t,
        gas_holes,
        gas_hole_d,
        [x_position, 115, board_z],
        [90, 0, 0]
    );

    color(sensor_color) {
        cyl_z(
            gas_sensor_d,
            gas_sensor_h,
            [x_position, 115, board_z + side * 8]
        );

        cyl_z(
            12,
            12,
            [x_position, 115, board_z + side * 22]
        );
    }
}

module gas_sensor_system() {
    mq_sensor(-1, 80);
    mq_sensor(-1, -60);
    mq_sensor(1, 80);
    mq_sensor(1, -60);
}

// -----------------------------------------------------------------------------
// FRONT SENSORS, LED, MIC AND SPEAKER
// -----------------------------------------------------------------------------

module front_environment_sensors() {
    pcb_board(
        bmp_bme_l,
        bmp_bme_w,
        bmp_bme_t,
        bmp_bme_holes,
        bmp_bme_hole_d,
        [156, 197, 0],
        [0, 0, 90]
    );

    color(component_color)
        cube_center(
            [bmp_bme_package_l, bmp_bme_package_h, bmp_bme_package_w],
            [160, 197, 0]
        );

    color(led_color)
        cube_center(
            [led_bar_l, led_bar_w, led_bar_h],
            [153, 170, 0]
        );

    color(component_color)
        cyl_x(mic_d, mic_h, [153, 150, -55]);

    color(component_color)
        cyl_x(speaker_d, speaker_h, [153, 118, 0]);
}

// -----------------------------------------------------------------------------
// IMU, GPS AND LORA
// -----------------------------------------------------------------------------

module imu_module() {
    pcb_board(
        mpu6050_l,
        mpu6050_w,
        mpu6050_t,
        mpu6050_holes,
        mpu6050_hole_d,
        [62, deck_y + deck_t / 2 + mpu6050_t / 2 + 3, 0]
    );

    color(component_color)
        cube_center([8, 5, 8], [62, deck_y + 8, 0]);
}

module gps_module() {
    pcb_board(
        gps_l,
        gps_w,
        gps_t,
        gps_holes,
        gps_hole_d,
        [-45, body_roof + 4, 0]
    );

    color(component_color)
        cube_center(
            [gps_package_l, gps_package_h, gps_package_w],
            [-45, body_roof + 8, 0]
        );
}

module lora_module() {
    pcb_board(
        lora_l,
        lora_w,
        lora_t,
        lora_holes,
        lora_hole_d,
        [-105, body_roof + 4, 0]
    );

    color(component_color)
        cube_center(
            [lora_package_l, lora_package_h, lora_package_w],
            [-105, body_roof + 8, 0]
        );
}

module antenna_system() {
    color(metal_color)
        cyl_y(
            antenna_d,
            antenna_h,
            [-105, body_roof + antenna_h / 2, 0]
        );

    color(component_color)
        cyl_y(8, 8, [-105, body_roof + 4, 0]);
}

// -----------------------------------------------------------------------------
// CAMERA SYSTEM
// -----------------------------------------------------------------------------

module front_camera() {
    color(component_color)
        cube_center([mg90s_l, mg90s_h, mg90s_w], [158, 194, 0]);

    color(component_color)
        cube_center([mg90s_l, mg90s_w, mg90s_h], [171, 204, 0]);

    color(camera_color)
        cube_center(
            [front_camera_l, front_camera_h, front_camera_w],
            [180, 213, 0]
        );

    color(metal_color)
        cyl_x(
            front_camera_lens_d,
            front_camera_lens_l,
            [200, 213, 0]
        );

    pcb_board(
        amg8833_l,
        amg8833_w,
        amg8833_t,
        amg8833_holes,
        amg8833_hole_d,
        [180, 213, -25],
        [0, 0, 90]
    );

    color(sensor_color)
        cube_center([8, 8, 8], [194, 213, -25]);
}

module top_camera() {
    color(metal_color)
        cyl_y(
            top_camera_mast_d,
            top_camera_mast_h,
            [80, body_roof + top_camera_mast_h / 2, 0]
        );

    color(camera_color)
        translate([80, body_roof + top_camera_mast_h + 15, 0])
            rotate([0, 0, -top_camera_tilt_deg])
                cube(
                    [top_camera_l, top_camera_h, top_camera_w],
                    center = true
                );

    color(metal_color)
        translate([80, body_roof + top_camera_mast_h + 15, 0])
            rotate([0, 0, -top_camera_tilt_deg])
                cyl_x(10, 8, [top_camera_l / 2 + 5, 0, 0]);
}

module camera_system() {
    front_camera();
    top_camera();
}

// -----------------------------------------------------------------------------
// COMPLETE ASSEMBLY
// -----------------------------------------------------------------------------

module sahayak_rev_c() {
    if (show_body_shell)    body_shell();
    if (show_body_deck)     middle_deck();
    if (show_suspension)    suspension_system();

    if (show_wheels || show_motors)
        drive_system();

    if (show_differential)  differential_system();
    if (show_electronics)   computing_hardware();

    if (show_sensors) {
        ultrasonic_system();
        gas_sensor_system();
        front_environment_sensors();
        imu_module();
        gps_module();
        lora_module();
    }

    if (show_camera_system) camera_system();
    if (show_antenna)       antenna_system();
}

sahayak_rev_c();
