// ME 696 magnetic robot: parametric mechanical prototype, NOT a verified final fit.
// Units: millimetres. CAD source is designed to be adapted to measured servo dimensions.
// Compile individual printable parts by setting part below (CLI: -D 'part="cube_cup"').
// Two copies of axis_rail + axis_slider can form stacked X/Y modules, with adequate
// spacers and independent servo mount brackets designed after actual servo measurements.
$fn = 48;
part = "layout"; // cube_cup, cube_lid, rotor_saddle, axis_rail, axis_slider, crank_disk, layout

magnet_side = 19.05;
magnet_clearance = 0.65; // per side for FDM and padding; change after print test
cup_inner = magnet_side + 2*magnet_clearance;
cup_outer = 39;
cup_bottom = 5;
cup_depth = 21.5;
lid_thickness = 4.5;
bolt_offset = 15.6;
bolt_clearance = 3.4; // M3 through-hole

rail_length = 160;
rail_width = 90;
rail_base = 5;
guide_inner = 70;
guide_wall = 6;
slider_length = 96;
slider_width = 69.2; // 0.8 total side clearance
slider_h = 5;
crank_radius = 10;
yoke_slot = 2*crank_radius + 6;
pin_clearance = 4.4;

module slot2d(total,diameter) { hull() {
  translate([-(total-diameter)/2,0]) circle(d=diameter);
  translate([(total-diameter)/2,0]) circle(d=diameter);
} }
module cube_cup() {
  difference() {
    translate([-cup_outer/2,-cup_outer/2,0]) cube([cup_outer,cup_outer,cup_bottom+cup_depth]);
    translate([-cup_inner/2,-cup_inner/2,cup_bottom]) cube([cup_inner,cup_inner,cup_depth+0.2]);
    for(x=[-bolt_offset,bolt_offset]) for(y=[-bolt_offset,bolt_offset])
      translate([x,y,-0.1]) cylinder(h=cup_bottom+cup_depth+0.2,d=bolt_clearance);
    // Horn mounting screws are hole-pattern dependent; only a center pilot is modeled.
    translate([0,0,-0.1]) cylinder(h=cup_bottom+0.2,d=3.2);
    // Tie / retention slots on two outside faces
    for(x=[-1,1]) translate([x*(cup_outer/2-2),0,cup_bottom+8])
      cube([4,7,5],center=true);
  }
}
module cube_lid() {
  difference() {
    translate([-cup_outer/2,-cup_outer/2,0]) cube([cup_outer,cup_outer,lid_thickness]);
    for(x=[-bolt_offset,bolt_offset]) for(y=[-bolt_offset,bolt_offset])
      translate([x,y,-0.1]) cylinder(h=lid_thickness+0.2,d=bolt_clearance);
  }
}
module rotor_saddle() {
  // L-mount with slotted base holes and universal strap slots.
  // 5mm upright. Servo horn center and fixation require measurement.
  difference() {
    union() {
      translate([-43,-25,0]) cube([86,50,6]);
      translate([-43,18,0]) cube([86,6,72]);
      for(x=[-37,37]) hull() {
        translate([x-3,6,5]) cube([6,18,3]);
        translate([x-3,18,35]) cube([6,6,3]);
      }
    }
    for(x=[-30,30]) for(y=[-13,12])
      translate([x,y,-0.1]) linear_extrude(height=6.2) slot2d(16,4);
    // Generic large clearance for output shaft and horn. Actual shaft axis must be aligned.
    translate([0,17.9,51]) rotate([90,0,0]) cylinder(h=6.2,d=18);
    for(x=[-23,23]) for(z=[23,62])
      translate([x,17.8,z]) rotate([90,0,0]) linear_extrude(height=6.4) slot2d(13,4);
  }
}
module axis_rail() {
  difference(){
    union() {
      translate([-rail_length/2,-rail_width/2,0]) cube([rail_length,rail_width,rail_base]);
      for(side=[-1,1]) translate([-rail_length/2,side*(guide_inner/2+guide_wall/2)-guide_wall/2,rail_base])
        cube([rail_length,guide_wall,guide_wall]);
    }
    // Central access for motor's crank pin beneath the slider
    translate([0,0,rail_base/2]) cube([55,32,rail_base+0.2],center=true);
    for(x=[-68,68]) for(y=[-29,29])
      translate([x,y,-0.1]) cylinder(h=rail_base+0.2,d=4.2);
  }
}
module axis_slider() {
  difference() {
    translate([-slider_length/2,-slider_width/2,0]) cube([slider_length,slider_width,slider_h]);
    // Scotch yoke: slot crosswise to direction of slide; crank pin moves within slot.
    linear_extrude(height=slider_h+0.2) slot2d(yoke_slot,pin_clearance);
    // slot2d runs along x; rotate 90 deg for the x-axis slide.
  }
}
module axis_slider_x() {
  difference() {
    translate([-slider_length/2,-slider_width/2,0]) cube([slider_length,slider_width,slider_h]);
    translate([0,0,-0.1]) linear_extrude(height=slider_h+0.2) rotate(90) slot2d(yoke_slot,pin_clearance);
    for(x=[-34,34]) for(y=[-23,23]) translate([x,y,-0.1]) cylinder(h=slider_h+0.2,d=3.4);
  }
}
module crank_disk() {
  difference() {
    cylinder(d=28,h=5);
    translate([0,0,-0.1]) cylinder(d=3,h=5.2);
    translate([crank_radius,0,-0.1]) cylinder(d=3.2,h=5.2);
    // NOTE: servo spline / horn pattern is NOT included. Bolt disk to original servo horn.
  }
}
module layout() {
  color("slategray") axis_rail();
  color("lightsteelblue") translate([0,0,rail_base+0.3]) axis_slider_x();
  color("darkorange") translate([-20,-110,0]) rotor_saddle();
  color("crimson") translate([72,-110,0]) cube_cup();
  color("gainsboro") translate([132,-110,0]) cube_lid();
  color("gold") translate([-70,-105,0]) crank_disk();
}
if (part == "cube_cup") cube_cup();
else if (part == "cube_lid") cube_lid();
else if (part == "rotor_saddle") rotor_saddle();
else if (part == "axis_rail") axis_rail();
else if (part == "axis_slider") axis_slider_x();
else if (part == "crank_disk") crank_disk();
else layout();
